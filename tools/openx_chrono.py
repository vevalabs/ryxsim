"""Convert an OpenX Assets vehicle (https://github.com/vevalabs/openx-assets) into a `ryxsim drive` vehicle.

    python tools/openx_chrono.py <model>.glb <model>.xoma <outdir> [--chrono-vehicle-data DIR | --model NAME]

Chrono moves a visual shape with the body it is attached to, and the wheels of a Chrono vehicle are bodies of
their own (the spindles). So the glTF is split into the body without wheels (chassis.glb) and one file per
wheel (wheel_<axle>_<side>.glb, centred on its hub, keeping its own mirroring); the glTF frame (y up) is kept.
The dynamics are Chrono's Audi JSON vehicle with the axles moved to the model's wheel centres (audi_vehicle.json)
and its TMeasy tire resized to the model's wheels (audi_tire.json), or, with --model NAME, the calibrated vehicle
model in the folder NAME next to <outdir> (vehicle-models layout: model.json and Chrono JSON files).
vehicle.json holds the wheel centres (glTF frame), the body's bounding box (the .xoma's: x forward, z up, from
the ground), the credits and the dynamics.
Only the standard library is used (PyChrono only to find Chrono's vehicle data when no folder is given).
"""
import argparse
import json
import os
import struct

TEMPLATE = "audi/json/"         # Chrono vehicle whose subsystems are reused
AXLE_X = (1.4412, -1.4803)      # its suspension locations (= wheel centres) [m]
STEERING_X = 1.2                # its rack-and-pinion location [m]


def read_chrono_json(path):
    """A Chrono JSON file; these may hold whole-line // comments."""
    with open(path) as fh:
        return json.loads("".join(line for line in fh if not line.lstrip().startswith("//")))


def read_glb(path):
    with open(path, "rb") as fh:
        data = fh.read()
    magic, _, _ = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF":
        raise ValueError(f"{path}: not a binary glTF")
    n = struct.unpack_from("<I", data, 12)[0]
    gltf = json.loads(data[20:20 + n])
    m = struct.unpack_from("<I", data, 20 + n)[0]
    return gltf, data[28 + n:28 + n + m]


def write_glb(path, gltf, binary):
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    binary += b"\0" * (-len(binary) % 4)
    with open(path, "wb") as fh:
        fh.write(struct.pack("<4sII", b"glTF", 2, 28 + len(js) + len(binary)))
        fh.write(struct.pack("<I4s", len(js), b"JSON") + js)
        fh.write(struct.pack("<I4s", len(binary), b"BIN\0") + binary)


def texture_refs(obj):
    """The texture-info dicts ({"index": texture, ...}) anywhere in a material."""
    if isinstance(obj, dict):
        if "index" in obj and isinstance(obj["index"], int):
            yield obj
        for k, v in obj.items():
            if k != "index":
                yield from texture_refs(v)
    elif isinstance(obj, list):
        for v in obj:
            yield from texture_refs(v)


def subset(gltf, binary, nodes, roots):
    """A standalone glTF of the scene `roots` (indices into `nodes`, a list of node dicts whose children index
    `nodes`) with only the meshes, materials, textures and buffer data they use."""
    out = {"asset": gltf["asset"], "scene": 0}
    for key in ("extensionsUsed", "extensionsRequired"):
        if key in gltf:
            out[key] = gltf[key]
    keep = {}                                           # old index -> new index, per array

    def take(kind, i):
        table = keep.setdefault(kind, {})
        if i not in table:
            table[i] = len(table)
            out.setdefault(kind, []).append(json.loads(json.dumps(gltf[kind][i])))
        return table[i]

    node_map = {}

    def walk(i):
        if i in node_map:
            return node_map[i]
        node = json.loads(json.dumps(nodes[i]))
        node_map[i] = len(out.setdefault("nodes", []))
        out["nodes"].append(node)
        if "mesh" in node:
            node["mesh"] = take("meshes", node["mesh"])
        if "skin" in node or "camera" in node:
            raise ValueError("skins and cameras are not supported")
        node["children"] = [walk(c) for c in node.get("children", [])] or None
        if node["children"] is None:
            del node["children"]
        return node_map[i]

    out["scenes"] = [{"nodes": [walk(r) for r in roots]}]
    for mesh in out.get("meshes", []):
        for prim in mesh["primitives"]:
            prim["attributes"] = {k: take("accessors", a) for k, a in prim["attributes"].items()}
            if "indices" in prim:
                prim["indices"] = take("accessors", prim["indices"])
            if "material" in prim:
                prim["material"] = take("materials", prim["material"])
            if "targets" in prim:
                raise ValueError("morph targets are not supported")
    for mat in out.get("materials", []):
        for ref in texture_refs(mat):
            ref["index"] = take("textures", ref["index"])
    for tex in out.get("textures", []):
        if "source" in tex:
            tex["source"] = take("images", tex["source"])
        if "sampler" in tex:
            tex["sampler"] = take("samplers", tex["sampler"])
    for acc in out.get("accessors", []):
        if "sparse" in acc:
            raise ValueError("sparse accessors are not supported")
        if "bufferView" in acc:
            acc["bufferView"] = take("bufferViews", acc["bufferView"])
    for img in out.get("images", []):
        if "bufferView" in img:
            img["bufferView"] = take("bufferViews", img["bufferView"])
    blob = bytearray()
    for view in out.get("bufferViews", []):
        if view.get("buffer", 0) != 0:
            raise ValueError("only the GLB's own buffer is supported")
        start = view.get("byteOffset", 0)
        blob += b"\0" * (-len(blob) % 4)
        chunk = binary[start:start + view["byteLength"]]
        view["byteOffset"] = len(blob)
        blob += chunk
    blob += b"\0" * (-len(blob) % 4)                   # VSG wants the buffer to fill the BIN chunk exactly
    if out.get("bufferViews"):
        out["buffers"] = [{"byteLength": len(blob)}]
    return out, bytes(blob)


def translation_only(node):
    if any(k in node for k in ("rotation", "scale", "matrix")):
        raise ValueError(f"node {node.get('name')!r} above a wheel is rotated or scaled; not supported")
    return node.get("translation", [0.0, 0.0, 0.0])


def mesh_extent(gltf, mesh):
    """Axis-aligned extent (min, max) of a mesh's vertices in its own frame."""
    acc = [gltf["accessors"][p["attributes"]["POSITION"]] for p in gltf["meshes"][mesh]["primitives"]]
    lo = [min(a["min"][k] for a in acc) for k in range(3)]
    hi = [max(a["max"][k] for a in acc) for k in range(3)]
    return lo, hi


def convert(glb, xoma, outdir, data=None, model=None):
    gltf, binary = read_glb(glb)
    nodes = gltf["nodes"]
    parent = {c: i for i, n in enumerate(nodes) for c in n.get("children", [])}
    wheels = {}                                         # "a_s" -> node index of Wheel_<axle>_<side>
    for i, n in enumerate(nodes):
        name = n.get("name", "")
        if name.startswith("Wheel_") and name.count("_") == 2:
            wheels[name[len("Wheel_"):]] = i
    if sorted(wheels) != ["0_0", "0_1", "1_0", "1_1"]:
        raise ValueError(f"{glb}: expected wheels Wheel_0_0, 0_1, 1_0, 1_1; found {sorted(wheels)}")
    os.makedirs(outdir, exist_ok=True)

    # body: the scene with the wheel subtrees cut off
    body = [dict(n) for n in nodes]
    for i in wheels.values():
        p = parent[i]
        body[p] = dict(body[p], children=[c for c in body[p]["children"] if c != i])
    roots = gltf["scenes"][gltf.get("scene", 0)]["nodes"]
    write_glb(os.path.join(outdir, "chassis.glb"), *subset(gltf, binary, body, roots))

    # wheels: each subtree on its own, its parents' translation (the hub) moved to vehicle.json
    centres = {}
    for key, i in sorted(wheels.items()):
        x = y = z = 0.0
        j = parent.get(i)
        while j is not None:
            tx, ty, tz = translation_only(nodes[j])
            x, y, z = x + tx, y + ty, z + tz
            j = parent.get(j)
        own = nodes[i].get("translation", [0.0, 0.0, 0.0])
        centres[key] = [round(x + own[0], 4), round(y + own[1], 4), round(z + own[2], 4)]
        node = {k: v for k, v in nodes[i].items() if k != "translation"}
        if "children" in node:                          # `nodes` follows the wheel, one place further
            node["children"] = [c + 1 for c in node["children"]]
        write_glb(os.path.join(outdir, f"wheel_{key}.glb"), *subset(gltf, binary, [node] + nodes, [0]))

    lo, hi = mesh_extent(gltf, nodes[wheels["0_0"]]["mesh"])   # wheel axle along the mesh's z
    radius, width = round(0.5 * (hi[0] - lo[0]), 4), round(hi[2] - lo[2], 4)
    with open(xoma) as fh:
        meta = json.load(fh)["metadata"]
    info = {"name": meta["name"], "source": os.path.basename(glb), "license": meta["license"],
            "copyrights": meta["copyrights"], "bounding_box": meta["boundingBox"], "wheels": centres,
            "wheel_radius": radius, "wheel_width": width}
    if model is not None:
        info["model"] = model
    else:
        info["engine"] = TEMPLATE + "audi_EngineSimpleMap.json"
        info["transmission"] = TEMPLATE + "audi_AutomaticTransmissionSimpleMap.json"
        fit_audi(glb, outdir, data, centres, radius, width)
    with open(os.path.join(outdir, "vehicle.json"), "w") as fh:
        json.dump(info, fh, indent=2)
        fh.write("\n")
    return info


def fit_audi(glb, outdir, data, centres, radius, width):
    """audi_vehicle.json and audi_tire.json: Chrono's Audi with its axles at the wheel centres and the tire resized."""
    front = [centres["0_0"][0], centres["0_1"][0]]
    rear = [centres["1_0"][0], centres["1_1"][0]]
    axle_x = (round(sum(front) / 2, 4), round(sum(rear) / 2, 4))

    vehicle = read_chrono_json(os.path.join(data, TEMPLATE, "audi_Vehicle.json"))
    vehicle["Name"] = os.path.splitext(os.path.basename(glb))[0]
    for axle, x in zip(vehicle["Axles"], axle_x):
        axle["Suspension Location"][0] = x
    vehicle["Steering Subsystems"][0]["Location"][0] = round(axle_x[0] - (AXLE_X[0] - STEERING_X), 4)
    vehicle["Wheelbase"] = round(axle_x[0] - axle_x[1], 4)
    with open(os.path.join(outdir, "audi_vehicle.json"), "w") as fh:
        json.dump(vehicle, fh, indent=2)
        fh.write("\n")

    tire = read_chrono_json(os.path.join(data, TEMPLATE, "audi_TMeasyTire.json"))
    tire["Name"] = vehicle["Name"] + " TMeasy tire"
    tire["Design"]["Unloaded Radius [m]"] = radius
    tire["Design"]["Width [m]"] = width
    with open(os.path.join(outdir, "audi_tire.json"), "w") as fh:
        json.dump(tire, fh, indent=2)
        fh.write("\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("glb")
    ap.add_argument("xoma")
    ap.add_argument("outdir")
    ap.add_argument("--chrono-vehicle-data", help="Chrono's vehicle data folder (default: PyChrono's)")
    ap.add_argument("--model", help="use this vehicle model folder (next to <outdir>) for the dynamics")
    a = ap.parse_args()
    data = a.chrono_vehicle_data
    if data is None and a.model is None:
        import pychrono.vehicle as veh
        data = veh.GetVehicleDataPath()
    if a.model is not None and not os.path.isfile(os.path.join(os.path.dirname(os.path.abspath(a.outdir)),
                                                                 a.model, "model.json")):
        ap.error(f"--model {a.model}: no {a.model}/model.json next to {a.outdir}")
    info = convert(a.glb, a.xoma, a.outdir, data, a.model)
    print(f"{info['name']}: wheel radius {info['wheel_radius']} m, wheels {info['wheels']}")


if __name__ == "__main__":
    main()
