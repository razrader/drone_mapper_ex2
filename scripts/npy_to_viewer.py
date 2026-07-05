#!/usr/bin/env python3
"""Renders one or two voxel-occupancy .npy maps as a self-contained HTML
viewer (Z-layer slider, color-coded cells, no server/build step needed - open
the output file directly in a browser). No numpy dependency (not available in
this environment) - reads the .npy header/body with plain struct/bytes.

Usage:
    scripts/npy_to_viewer.py <map.npy> [-o out.html]
    scripts/npy_to_viewer.py <output.npy> <hidden.npy> [-o out.html]   # diff mode

VoxelOccupancy raw byte values (int8, see include/drone_mapper/types/MapTypes.h):
    PotentiallyOccupied = -3 (253)
    OutOfBounds         = -2 (254)
    Unmapped            = -1 (255)
    Empty               =  0
    Occupied            =  1
Raw values > 1 (Minecraft/ClassicCube block IDs) are clamped to Occupied, same
as Map3DImpl::atVoxel.
"""
import argparse
import html
import json
import struct
import sys

OCCUPANCY_NAMES = {
    -3: "PotentiallyOccupied",
    -2: "OutOfBounds",
    -1: "Unmapped",
    0: "Empty",
    1: "Occupied",
}


def load_npy(path):
    with open(path, "rb") as fh:
        magic = fh.read(6)
        if magic != b"\x93NUMPY":
            raise ValueError(f"{path}: not a .npy file (bad magic)")
        major, _minor = fh.read(2)
        if major == 1:
            (header_len,) = struct.unpack("<H", fh.read(2))
        else:
            (header_len,) = struct.unpack("<I", fh.read(4))
        header = fh.read(header_len).decode("latin1")
        meta = eval(header, {"__builtins__": {}}, {})  # header is a literal Python dict
        shape = meta["shape"]
        descr = meta["descr"]
        if descr.lstrip("<>|") not in ("u1", "i1"):
            raise ValueError(f"{path}: unsupported dtype {descr!r} (expected 1-byte int)")
        data = fh.read()
        expected = 1
        for dim in shape:
            expected *= dim
        if len(data) < expected:
            raise ValueError(f"{path}: truncated file, expected {expected} bytes, got {len(data)}")
        return shape, data


def rawToOccupancy(byte_val):
    # uint8 -> int8 reinterpretation (two's complement), then clamp raw values
    # >1 to Occupied - mirrors Map3DImpl::atVoxel exactly.
    signed = byte_val - 256 if byte_val > 127 else byte_val
    if signed > 1:
        return 1
    if signed in OCCUPANCY_NAMES:
        return signed
    return signed  # unrecognized negative value, left as-is for visibility


def flatten(shape, data):
    sx, sy, sz = shape
    voxels = []
    for x in range(sx):
        for y in range(sy):
            for z in range(sz):
                idx = x * sy * sz + y * sz + z
                voxels.append(rawToOccupancy(data[idx]))
    return voxels


def build_single(shape, voxels):
    return {
        "mode": "single",
        "shape": shape,
        "voxels": voxels,
    }


def build_diff(shape_a, voxels_a, shape_b, voxels_b, offset_b=(0, 0, 0)):
    # Map a's (the output map's) voxel (x,y,z) corresponds to map b's (the
    # hidden map's) voxel (x+offset_b[0], y+offset_b[1], z+offset_b[2]) - the
    # two maps generally have different origins/shapes (the output map is
    # sized to the mission's bounded sub-region, the hidden map covers the
    # whole simulation), see SimulationRunFactoryImpl::buildHiddenMapConfig
    # vs its output_config. offset_b is in voxel-index units (same
    # resolution assumed for both maps - pass --offset in cm and a
    # --resolution to convert, or precompute the voxel offset yourself).
    sx, sy, sz = shape_a
    sx_b, sy_b, sz_b = shape_b
    ox, oy, oz = offset_b

    def idx_a(x, y, z):
        return x * sy * sz + y * sz + z

    def idx_b(x, y, z):
        return x * sy_b * sz_b + y * sz_b + z

    # Per-voxel diff category, from the *output* map's (a) perspective against
    # the *hidden* ground truth (b):
    #   match_empty / match_occupied - output agrees with hidden
    #   unmapped                     - output never resolved this voxel
    #   out_of_hidden_range          - b has no corresponding voxel at all
    #   dangerous_false_empty        - output says Empty, hidden says Occupied:
    #                                   the one direction that's a genuine safety
    #                                   bug (isPositionSafe would have treated
    #                                   this as safe to fly into) - never expected
    #                                   to happen, always worth investigating.
    #   conservative_mismatch        - output is *more* cautious than reality
    #                                   (Occupied/PotentiallyOccupied vs a hidden
    #                                   Empty, or PotentiallyOccupied vs hidden
    #                                   Occupied) - imprecise but never unsafe,
    #                                   since isPositionSafe treats anything
    #                                   != Empty identically as unsafe.
    diff = [None] * (sx * sy * sz)
    voxels_b_aligned = [-2] * (sx * sy * sz)  # OutOfBounds by default
    for x in range(sx):
        for y in range(sy):
            for z in range(sz):
                bx, by, bz = x + ox, y + oy, z + oz
                ia = idx_a(x, y, z)
                a = voxels_a[ia]
                if not (0 <= bx < sx_b and 0 <= by < sy_b and 0 <= bz < sz_b):
                    diff[ia] = "out_of_hidden_range"
                    continue
                b = voxels_b[idx_b(bx, by, bz)]
                voxels_b_aligned[ia] = b
                if a == -1:
                    diff[ia] = "unmapped"
                elif a == b:
                    diff[ia] = "match_occupied" if a == 1 else "match_empty"
                elif a == 0 and b == 1:
                    diff[ia] = "dangerous_false_empty"
                else:
                    diff[ia] = "conservative_mismatch"
    return {
        "mode": "diff",
        "shape": list(shape_a),
        "voxels_a": voxels_a,
        "voxels_b": voxels_b_aligned,
        "diff": diff,
    }


HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Voxel map viewer</title>
<style>
  body { font-family: system-ui, sans-serif; margin: 16px; background: #1e1e1e; color: #ddd; }
  h1 { font-size: 16px; }
  .controls { margin-bottom: 12px; display: flex; gap: 16px; align-items: center; flex-wrap: wrap; }
  .grid { display: grid; gap: 1px; background: #444; border: 1px solid #444; width: fit-content; }
  .cell { width: 18px; height: 18px; }
  .legend { display: flex; gap: 12px; margin: 8px 0; flex-wrap: wrap; font-size: 12px; }
  .swatch { display: inline-block; width: 12px; height: 12px; margin-right: 4px; vertical-align: middle; border: 1px solid #666; }
  #info { margin-top: 8px; font-size: 12px; min-height: 1.2em; }
  select, input[type=range] { vertical-align: middle; }
  .modebtn { cursor: pointer; padding: 2px 8px; border: 1px solid #666; background: #2d2d2d; color: #ddd; border-radius: 3px; }
  .modebtn.active { background: #4a7; color: #111; border-color: #4a7; }
</style>
</head>
<body>
<h1>DATA_TITLE</h1>
<div class="controls">
  <label>Z layer: <input id="zSlider" type="range" min="0" max="0" value="0"><span id="zLabel"></span></label>
  <span id="viewButtons"></span>
</div>
<div class="legend" id="legend"></div>
<div class="grid" id="grid"></div>
<div id="info"></div>
<script>
const DATA = DATA_JSON;

const COLORS = {
  Unmapped: "#555555",
  Empty: "#e8e8e8",
  Occupied: "#c0392b",
  PotentiallyOccupied: "#e67e22",
  OutOfBounds: "#000000",
  match_empty: "#e8e8e8",
  match_occupied: "#2e7d32",
  dangerous_false_empty: "#ff00ff",
  conservative_mismatch: "#e67e22",
  unmapped: "#555555",
  out_of_hidden_range: "#333366",
};
const OCC_NAME = {"-3":"PotentiallyOccupied","-2":"OutOfBounds","-1":"Unmapped","0":"Empty","1":"Occupied"};

const [sx, sy, sz] = DATA.shape;
const zSlider = document.getElementById("zSlider");
zSlider.max = sz - 1;
zSlider.value = Math.floor(sz / 2);
const zLabel = document.getElementById("zLabel");
const grid = document.getElementById("grid");
const info = document.getElementById("info");
grid.style.gridTemplateColumns = `repeat(${sx}, 18px)`;

let viewMode = DATA.mode === "diff" ? "diff" : "single";

function idx(x, y, z) { return x * sy * sz + y * sz + z; }

function legendFor(mode) {
  const legend = document.getElementById("legend");
  legend.innerHTML = "";
  const entries = mode === "diff"
    ? [["match_empty", "matches (empty)"], ["match_occupied", "matches (occupied)"], ["dangerous_false_empty", "DANGEROUS: said Empty, was Occupied"], ["conservative_mismatch", "conservative mismatch (safe)"], ["unmapped", "unmapped"], ["out_of_hidden_range", "outside hidden map"]]
    : [["Empty", "Empty"], ["Occupied", "Occupied"], ["Unmapped", "Unmapped"], ["PotentiallyOccupied", "PotentiallyOccupied"], ["OutOfBounds", "OutOfBounds"]];
  for (const [key, label] of entries) {
    const span = document.createElement("span");
    span.innerHTML = `<span class="swatch" style="background:${COLORS[key]}"></span>${label}`;
    legend.appendChild(span);
  }
}

function setupViewButtons() {
  const container = document.getElementById("viewButtons");
  if (DATA.mode !== "diff") { container.style.display = "none"; return; }
  container.innerHTML = "";
  const modes = [["diff", "Diff"], ["a", "Output map"], ["b", "Hidden map"]];
  for (const [key, label] of modes) {
    const btn = document.createElement("span");
    btn.className = "modebtn" + (key === viewMode ? " active" : "");
    btn.textContent = label;
    btn.onclick = () => { viewMode = key; render(); setupViewButtons(); legendFor(key === "diff" ? "diff" : "single"); };
    container.appendChild(btn);
    container.appendChild(document.createTextNode(" "));
  }
}

function cellColorAndName(x, y, z) {
  const i = idx(x, y, z);
  if (DATA.mode === "diff") {
    if (viewMode === "diff") {
      const d = DATA.diff[i];
      return [COLORS[d], d];
    }
    const raw = viewMode === "a" ? DATA.voxels_a[i] : DATA.voxels_b[i];
    const name = OCC_NAME[String(raw)] || ("raw:" + raw);
    return [COLORS[name] || "#888", name];
  }
  const raw = DATA.voxels[i];
  const name = OCC_NAME[String(raw)] || ("raw:" + raw);
  return [COLORS[name] || "#888", name];
}

function render() {
  const z = parseInt(zSlider.value, 10);
  zLabel.textContent = ` ${z} / ${sz - 1}`;
  grid.innerHTML = "";
  for (let y = 0; y < sy; y++) {
    for (let x = 0; x < sx; x++) {
      const [color, name] = cellColorAndName(x, y, z);
      const cell = document.createElement("div");
      cell.className = "cell";
      cell.style.background = color;
      cell.title = `(${x}, ${y}, ${z}) = ${name}`;
      cell.onmouseenter = () => { info.textContent = `voxel (${x}, ${y}, ${z}) = ${name}`; };
      grid.appendChild(cell);
    }
  }
}

zSlider.addEventListener("input", render);
legendFor(viewMode);
setupViewButtons();
render();
</script>
</body>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map_a", help="output (or single) .npy map")
    parser.add_argument("map_b", nargs="?", help="optional hidden/ground-truth .npy map, for diff mode")
    parser.add_argument("-o", "--output", default="viewer.html", help="output HTML file (default: viewer.html)")
    parser.add_argument(
        "--offset", nargs=3, type=int, metavar=("OX", "OY", "OZ"), default=(0, 0, 0),
        help="voxel-index offset from map_a into map_b (map_a voxel (x,y,z) -> map_b voxel "
             "(x+OX,y+OY,z+OZ)) - needed when the two maps have different origins/shapes, e.g. "
             "an output map sized to mission bounds vs a hidden map covering the whole simulation. "
             "Default (0,0,0) assumes identical grids.")
    args = parser.parse_args()

    shape_a, data_a = load_npy(args.map_a)
    voxels_a = flatten(shape_a, data_a)

    if args.map_b:
        shape_b, data_b = load_npy(args.map_b)
        voxels_b = flatten(shape_b, data_b)
        payload = build_diff(shape_a, voxels_a, shape_b, voxels_b, offset_b=tuple(args.offset))
        title = f"{args.map_a} vs {args.map_b} (diff, offset={tuple(args.offset)})"
    else:
        payload = build_single(shape_a, voxels_a)
        title = args.map_a

    out_html = HTML_TEMPLATE.replace("DATA_TITLE", html.escape(title)).replace(
        "DATA_JSON", json.dumps(payload)
    )
    with open(args.output, "w") as fh:
        fh.write(out_html)
    print(f"wrote {args.output} ({len(out_html)} bytes)")


if __name__ == "__main__":
    main()
