#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compile the 2419 mesh admission, prefix planner and params writer on the host."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[6] / "drivers/gpu/drm/asahi/g15"


def item(file, marker):
    source = (ROOT / file).read_text()
    start = source.index(marker)
    depth = 0
    for end in range(source.index("{", start), len(source)):
        depth += (source[end] == "{") - (source[end] == "}")
        if not depth:
            return source[start:end + 1]
    raise ValueError(marker)


def section(source, start, stop):
    first = source.index(start)
    return source[first:source.index(stop, first)]


def uapi_struct(header, name):
    # Bind the simple fixed-width fields of these public C records.
    body = section(header, f"struct {name} {{", "};").split("{", 1)[1]
    fields = []
    for field in body.strip().split(";"):
        if not field.strip():
            continue
        ty, member, count = re.fullmatch(
            r"\s*(?:__|struct )(\w+)\s+(\w+)(?:\[(\w+)\])?\s*", field).groups()
        fields.append(f"pub {member}: [{ty}; {count}]," if count else f"pub {member}: {ty},")
    derives = "Copy, Clone" if name.endswith("params_global") else "Copy, Clone, Default"
    return f"#[repr(C)] #[derive({derives})] pub struct {name} {{\n" + "\n".join(fields) + "\n}"


def write_sources(path):
    header = (ROOT.parents[4] / "include/uapi/drm/asahi_drm.h").read_text()
    header = re.sub(r"/\*.*?\*/", "", header, flags=re.S)
    clusters = re.search(r"#define DRM_ASAHI_MAX_CLUSTERS\s+(\d+)", header)[1]
    types = ("params_global", "helper_program", "bg_eot", "zls_buffer", "timestamp",
             "timestamps", "render_ray_query_stage")
    uapi = [f"const DRM_ASAHI_MAX_CLUSTERS: usize = {clusters};"]
    uapi += [uapi_struct(header, "drm_asahi_" + name) for name in types]
    uapi += ["#[derive(Default)]", item("wire.rs", "pub(crate) struct drm_asahi_cmd_render {")]
    wire = (ROOT / "wire.rs").read_text()
    uapi += [section(wire, "#[allow(non_upper_case_globals)]", "/// What `Gpu::feature_flags`"),
             section(wire, "pub(crate) const SHARED_FEATURE_FLAGS", "/// Ioctl types")]
    (path / "uapi.rs").write_text("\n".join(uapi))

    flags = re.findall(r"DRM_ASAHI_RENDER_(\w+) = \(1U << (\d+)\)", header)
    (path / "flags.rs").write_text("\n".join(f"const {name}: u32 = 1 << {bit};"
                                              for name, bit in flags))
    command = (ROOT / "command.rs").read_text()
    checks = section(command, "let allowed = render_flags |", "counts[RENDER] += 1;")
    sources = [item("command.rs", marker) for marker in ("pub(crate) fn render_flags(",
               "fn helper_is_empty(", "fn geometry_bytes(", "fn check_render(")]
    sources += ["fn structural(cmd: &uapi::drm_asahi_cmd_render, render_flags: u32) -> Result {"
                " let entry = Entry { payload: &[0; 256] }; " + checks + "Ok(()) }",
                item("params.rs", "pub(crate) fn fill(")]
    (path / "validation.rs").write_text("\n".join(sources))

    layouts = []
    for name, file in (("T6030", "hw.rs"), ("T6031", "hw/t6031.rs")):
        layout = item(file, "pub(crate) const LAYOUT: Layout = Layout {")
        mesh = re.findall(r"\bmesh_output: (true|false),", layout)
        assert len(mesh) == 1, (file, mesh)
        layouts.append(f"const {name}_LAYOUT: Layout = Layout {{ mesh_output: {mesh[0]} }};")
    (path / "layouts.rs").write_text("\n".join(layouts))

    engine = (ROOT / "engine.rs").read_text()
    planner = section(engine, "let posted = if self.recovery.reinit", "// The picked pass slots")
    (path / "plan.rs").write_text("{\n" + planner + "Ok((end, prime_mesh, f.mesh_output))\n}")
    hold = section(engine, "if self.engine.flights.len() >= max_inflight", "self.engine.stats.hold")
    (path / "hold.rs").write_text("{\n" + hold + " return true; } false }")
    (path / "floor.rs").write_text("impl Pools {\n" + item("pools.rs", "pub(crate) fn mesh_floor(") + "\n}")
    pools = (ROOT / "pools.rs").read_text()
    select = section(pools, "let initial = if mesh_output", "self.pools.init(initial)")
    init = item("pools.rs", "fn init(&mut self, initial: u32)")
    check = section(init, "if initial > self.ledger.backed", "for e in 0..2")
    reset = section(init, "self.ledger.reinit();", "self.exhausted_logged")
    (path / "prime.rs").write_text("{\n" + select + "self.pools.init(initial)\n}")
    (path / "reset.rs").write_text("{\n" + check + reset + "Ok(())\n}")
    chunk = re.search(r"pub\(crate\) const CHUNK_BLOCKS: u32 = \d+;",
                      (ROOT / "pools/growth.rs").read_text())[0]
    (path / "chunk.rs").write_text(chunk)


def main():
    with tempfile.TemporaryDirectory() as temporary:
        path = Path(temporary)
        write_sources(path)
        source = path / "mesh_fixture.rs"
        shutil.copyfile(Path(__file__).with_name(source.name), source)
        binary = path / "mesh"
        subprocess.run([os.environ.get("HOSTRUSTC", "rustc"), "--edition=2021",
                        "--test", source, "-o", binary], check=True)
        subprocess.run([binary], check=True)


if __name__ == "__main__":
    main()
