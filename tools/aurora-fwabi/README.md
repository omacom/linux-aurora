# fwabi: firmware tables from facts files

Drivers for Apple coprocessors (ANE, AVE, DCP, GPU, ISP) carry per-firmware-build
tables: code pins, preload sizes, command sizes, method numbers. fwabi
computes these facts from each macOS restore image and writes them to a facts
file next to the driver. The generators here turn a facts file into the C or
Rust table the driver uses.

Phase 1 is equivalence: a generator's `--check` must reproduce the hand-written
table exactly before any table is replaced. The tests run under
`tools/asahi/run-host-tests.py` (suites `fwabi-*`). Each test has mutations
that must fail.

- `mt7932-join-gen.py` emits the station request lengths and RAM image
  entries from `mt7932-join.json`. Its `--check` compares them with
  `protocol.h` and `firmware.h`. Builds sharing an image must agree.
- `ane-fw-gen.py`: `drivers/accel/ane/ane-fw-facts.json` to the ANE code pins
  and preload fields (`ane_fw_platform.c`).
- `ave-fw-gen.py`: `drivers/media/platform/apple/ave/ave-fw-facts.json` to the
  build CRC defines (`ave.h`) and build rows (`ave-drv.c`); the check also
  covers variants that carry their sizes in `.fw_text_size`/`.fw_data_size`.
- `ave-command-check.py`: `drivers/media/platform/apple/ave/ave-command-facts.json`
  (per macOS 27 build and codec, the size of the Start and Process commands
  and the words the macOS driver reads or writes in them) against the
  `ave_layout_26a428` and `ave_layout_26b123` rows of `ave-layout.c`, each with
  its own macro arguments, and the width `ave-writer.c` stores each field
  with. Its OPEN list names the offsets the macOS driver only copies in bulk,
  NARROW the stores wider than the macOS access, and TRACED the offsets that
  come from a trace of another build.
- `dcp-fw-gen.py`: `drivers/gpu/drm/apple/dcp-fw-facts.json` (method tags and
  payload sizes per firmware interface) to a method shape table; `--all`
  proves every tag of each driver method table (`BINDINGS`) is a method of
  its interface.
- `gpu-fw-gen.py`: `drivers/gpu/drm/asahi/gpu-fw-facts.json` (per firmware
  build and GPU: the InitData allocation size table, the root
  version word, the main secondary kind) to Rust constants. The check binds
  each hand table to the fact it models (allocation arrays, version words, the
  u16 interface-version array, fixed-size structs) across `g17/fw/m5/`,
  `g18/fw/` and `g17/fw/initdata/v26b123.rs`. `--coverage` lists the facts no
  driver table carries yet. On 27.2 the G17P driver encodes the common
  policy, so its 23-entry table takes the G18G policy extent from the same
  build. The generator preserves the G17P region C size and omits the AON
  PTD. Both checks reject a different policy extent. A build marked
  `same_as` has the same interface as another (27.2.1 = 27.2). The M3 GPUs
  (G15G, G15S, G15C) and the M4 G16G (T8132) build InitData from fixed
  structures, not an allocation table (`"model": "struct"`), so their facts
  are the root version word only; the check binds it to the `version` of the
  G15G/G15S 27.2 `Layout` and of `V26B123` (G16G) in `g16/fw/initdata.rs`. The G15C word (T6031/T6034) is computed but no driver
  layout uses it yet.
- `ane-pin-check.py`: `drivers/accel/ane/ane-legacy-facts.json` (the ANE
  images a 13.5 boot stub preloads: payload size and SHA-256, the Mach-O
  header, both segments, the five `__rtk_patch` record addresses and the ASC
  tunables block) checked against the pinned `ane_fw_image` structs of
  `ane_fw_validate.h` (selene for T6020/T6021/T6022, bia for T8112), which
  the T602x staged loader validates and patches. The 27.x images carry none
  of those symbols, so they have no row: the staged loader is 13.5 only.
- `mt7932-config-gen.py` emits the station configuration file check from
  the original record counts in `mt7932-config.json`. Its `--check` compares
  the guard in `mt_stock_config` before the driver adds PHY settings.
- `isp-fw-gen.py`: `drivers/media/platform/apple/isp/isp-fw-facts.json` (the
  opcode the ISP firmware's own command table gives each command, and the
  size of the set-file-load command the macOS camera driver builds per
  release) checked against `isp-cmd.h`, the 0x14/0x18 set-file-load layout
  switch in `isp-cmd.c` and the release mapping in `isp_read_fw_version()`.
  The opcodes are the same in every ISP image from 12.4 to 27.2.1; the
  set-file-load command is 0x14 bytes (32-bit address) on 12.x and 0x18
  (64-bit) from 13.5 on. A release the driver does not admit is listed, not
  failed (it falls back to the 12.x layout, which such firmware refuses).

- `gpu-regslot-check.py`: `drivers/gpu/drm/asahi/gpu-regslot-facts.json`
  (per firmware build and GPU class, the register-table slots whose window
  is an offset into the GPU's SGX block, and per chip the windows at fixed
  physical addresses and the SGX windows the host places, from the restore
  image) against the 27.2 register tables selected by `hw/t*.rs`. Every
  computed slot must appear in the table. SGX-relative slots must use
  `Sgx(offset)` with the same relative address. Physical and host-placed
  SGX slots must have a zero relative address. Each installed slot must
  match its single window's base and size. The G13G and G14G software
  interrupt page in slot 0 must match its base and size and stay unmapped.
  G14X installs slot 0. The MCache, streaming codec and ANE doorbell
  physical slots may omit the mapping. For these
  the checker verifies the first base and reports any extra windows.
  On G14X it also checks that the selected default MCC mask sets one low
  bit per distinct MCache window in slot 3. The check covers the driver
  default only. It cannot verify a live `active-mcc-bit-vector`. The M1
  Pro/Max/Ultra class (G13X) carries the same SGX-relative slots as the M1
  (G13G); its chips get facts with its 27.2 table.

- `gpu-cluster-check.py`: the `clusters` entry of
  `drivers/gpu/drm/asahi/gpu-fw-facts.json` (the objects of the two shared
  init-data allocations in order, and their packing rule) against the
  cluster offsets and sizes in `g18/fw/`, `m5/` and `g17/fw/m5/initdata.rs`,
  and against the order in which the driver's own layout functions list the
  same objects.
- `gpu-struct-check.py`: `drivers/gpu/drm/asahi/gpu-initdata-fields.json`
  (per firmware build, GPU and init-data object, the fields the macOS GPU
  driver stores to when it builds the init data, from the restore image's
  kernelcache) against the root and main-configuration encoders in
  `g18/fw/initdata.rs` for each profile with facts: J700 G17P (25G83), J813
  G17G (25G76), J873 G18G (26A428, 26B123). Every constant-addressed driver write of that
  profile must lie inside fields the builder writes in the same role; the
  field the driver leaves zero must be unwritten; each root size must end at
  its role's last field (G18G roots are 0xc8 for both roles, so the primary
  root only has to hold its fields). Writes the builder makes through computed addresses (channel table,
  control ring) or that were measured at handoff are listed with a reason and
  fail the check if the facts start to cover them. A new encoder write must
  be classified. The hardware-data object and region C ('hw_objects': direct
  stores, register-indexed array starts, and offsets the builder hands to a
  callee that fills them) are checked from the HW table: a field must start
  at the driver's offset and hold its width; per-entry tables and ladders
  filled in loops must start where the builder starts an array or a filled
  range; firmware-owned words the driver leaves zero must be unwritten. Every
  constant offset in encode_hw_data and encode_g18g_26a428_hw_data must be
  in HW. Primary status B, which the firmware and the macOS driver share at
  run time, is checked by access: the macOS driver must load or store exactly
  at the driver's offset with the same width (FW-control state/ring, config
  header, link word/pointer, the G18G recovery epoch/state/host/command/
  reason/detail). The G18G policy pointers are checked as fields, for 26B123
  after the driver's G18G_26B123_POLICY_BANDS; the G18G status config link
  word/pointer by access, for 26B123 after G18G_26B123_STATUS_CONFIG_BANDS.
  Every 26A428 scalar field of both objects below the last band must move
  onto a 26B123 field of the same size, which proves the band tables.
  The FastDie controller offsets are checked as fields of the G17 policy
  block (fw+0x2d8 on 25G83) and status config (fw+0xcd8). ALLOC lists size
  constants that must equal an entry of a generated allocation table (the
  M5 25G76 hardware-data, status config and AON PTD sizes; the J700 status
  config offset, which follows status B). COPIES: every constant of
  `m5/initdata.rs` and `g17/fw/m5/initdata.rs` that has the name of a proven
  constant must equal it (82 copies, MAIN_SECONDARY_KIND among them; the G17
  builder's COMMON26_X constants are copies of the proven G18G_26A428_X).

- `gpu-ver-layout-check.py`: the per-version (`#[ver]`) fields of the classic
  firmware structs (`drivers/gpu/drm/asahi/fw/`) against `gpu-ver-fields.json`:
  the offsets and widths of the loads and stores the macOS side makes to each
  covered object, in every (G, V) combination `rust/macros/versions.rs`
  instantiates (12.3 21E230, 12.4 21F2081 and 13.5 22G74 restore images). The
  init data (`initdata::<Struct>`: HwDataA, HwDataB, Globals, the runtime
  pointers, the fragment statistics and the root) has both the kext's accesses
  and the firmware's. Kext
  objects (QueueInfo) come from the kernelcache; the seven microsequence ops
  (`microseq::<Op>`) come from the ARM GPU firmware of the same images (the
  interpreter's loads and stores through the op pointer, per opcode; armfw_g13g,
  armfw_g14g, and armfw_g14c for G14X). The Run* work commands (vertex,
  fragment, compute) and the structs behind command and op pointers (job
  parameters, tiling parameters, the event notifier) come from the same
  firmware: the loads and stores its command consumers make through the command
  pointer and through the pointers loaded from it. The channel messages
  (`channels::<Msg>`) come from the same firmware: the stride of the ring
  that carries each one (`size`), and for the device-control messages the
  loads each case of the firmware's dispatch makes through the message
  (`cases`, compared with the variant whose discriminant is the case number;
  tagged enums, their `#[ver]` variants and version-dependent consts are
  modelled). Every
  access must start a field of that combination's layout, cover whole
  consecutive fields, lie inside an opaque byte array or read the high word of
  an 8-byte field, and no `Pad` (the driver leaves those zero), unless it is listed (UNMATCHED, with a reason); a load the
  firmware uses as a base (kind `ptr`) must be 8 bytes at a GPU pointer field
  (or inside an opaque byte array). Every `#[ver]`
  field of a covered struct, and of the structs embedded in it, must be needed by
  the facts (flipping its condition makes an access miss), or it must be listed
  with a reason. A source file whose every `#[ver]` is such a field is bound
  (today: `fw/workqueue.rs`, `fw/microseq.rs`, `fw/vertex.rs`,
  `fw/fragment.rs`, `fw/compute.rs`, `fw/event.rs`, `fw/channels.rs`,
  `fw/buffer.rs` and `fw/initdata.rs`), and so is a driver file whose every `#[ver]` gates the code
  that fills such a field (`buffer.rs`, `workqueue.rs`). A `#[ver]` on an
  assignment `s.<field> = ...` in a covered struct's `impl Default` counts when
  it repeats that field's own condition.

- `gpu-struct-layout-check.py`: the G17 table-model firmware structs against
  `gpu-initdata-fields.json`. It computes each struct's repr(C) layout from
  the Rust definition: HwData25G83 at the M4 Pro/Max (G16X)
  25G83 hardware data, whose power-configuration offsets are checked too,
  AuxPerfTable at both of its places in it, and RegisterTable at +0x640 of the
  26A428 and 26B123 hardware data (filled by the builder in a 60-entry loop). Every scalar field must be a builder
  field, array start or callee-filled offset. The exceptions are unk_* fields
  inside stored bytes and the listed unwritten or not-built fields (each with a
  reason). RegionCPrefix: every legacy (25G83, 25G76) region C field must land,
  after the driver's +4 split at +0x38, on a G18G (26A428, 26B123) builder field,
  apart from two listed drops; the three words it writes must be G18G fields.
  For G16X on 26B123, the check compares the G16S and G16C configuration IDs,
  the 23 power-state offsets and the six positions where the variants differ.
  It checks that the startup code passes both sets of overrides and places
  the power limit in the enabled target group. The two limiter indices must
  match the highest two states in the logical performance map. Both relative
  tables and their write loop must cover that map. Tuning values stay out of
  the facts file.

- `gpu-g14-objects-check.py`: `drivers/gpu/drm/asahi/gpu-g14-objects.json`
  (per G14 family, the allocation size of every init-data object of the macOS
  27.2 GPU driver and its direct accesses to the hardware data, controller,
  Globals, control object and power record) against `g14_v27_2_abi.rs`,
  `gpu/v27_2.rs` and `m3/m3_init_26.rs`: the object and record sizes of
  LAYOUT_G14G and LAYOUT_G14X, the ring and log geometry, the recovery, flush,
  power, auxiliary operating-point, DPE and shared power table words, and every
  GLOBALS_PROGRESS word where each family's Globals runs put it.

- `gpu-g14-records-check.py`: `drivers/gpu/drm/asahi/gpu-g14-stream-records.json`
  (per build, the StartCompute, Timestamp and FinishCompute records the macOS
  GPU driver writes into a G14G compute stream: opcode, cursor advance and
  stored fields, from the restore image's kernelcache) against
  `g14_v27_2_abi.rs`: the StartCompute/FinishCompute opcodes, the three record
  sizes, the G14G StartCompute word constants, and every literal-offset write
  encode_compute makes into the Timestamp and FinishCompute records. The same
  facts hold the StartVertex/FinalizeVertex and StartFragment/FinalizeFragment
  records; against `g14_v27_2_render.rs` and `RENDER_G14G` the check proves the
  opcodes encode_vertex/encode_fragment store, the Start record sizes
  (`start_bytes`), FINALIZE_VERTEX_RECORD/FINALIZE_FRAGMENT_RECORD, and every
  literal-offset write into those four records. Timestamp (3, 0x80000003 with
  its start flag) and the end word finishEncode stores (0x40000002, 4 bytes)
  bind TIMESTAMP, TIMESTAMP_START, STREAM_END, WORD_OP_BYTES and the render
  timestamp_op.

- `gpu-fw-access-check.py`: `drivers/gpu/drm/asahi/gpu-fw-accesses.json` (per
  macOS build and GPU image, what the ARM GPU firmware itself loads and stores
  around its recovery state and at the end of the hardware data) against
  `g18/fw/initdata.rs`, `g17/fw/m5/initdata.rs` and `g14_v27_2_abi.rs`: the
  recovery words and the start of the recovery-info array, the completion
  descriptor stride and cursor, the hardware-data fixed word, and the one word
  27.3 inserts. The macOS driver touches few of these, so no kext fact proves
  them.

- `gpu-g14-commands-check.py`: `drivers/gpu/drm/asahi/gpu-g14-commands.json`
  (per G14 family, the fields the macOS 27.2 GPU driver stores to in its
  compute, vertex and fragment commands, the G14G job parameters and the G14X
  register lists) against `g14_v27_2_abi.rs` and `g14_v27_2_render.rs`: the
  compute command words of COMPUTE_G14G and COMPUTE_G14X, where the job
  parameters begin, the RENDER_G14X runs, and the place, format, registers and
  order of the three G14X register lists.

- `gpu-initdata-shapes-check.py`: `drivers/gpu/drm/asahi/gpu-initdata-shapes.json`
  (the InitData tables the macOS GPU driver fills in loops, which
  `gpu-initdata-fields.json` cannot list) and the object sizes of
  `gpu-fw-facts.json` against the three G17/G18 InitData encoders: the channel
  table, ring states, register map, status block and device control ring, and
  that the main configuration, region C and status block hold macOS's object.

- `gpu-g14-queues-check.py`: the queue numbers, ring places, timeout record, per-command
  record, FwUtil tunables and auxiliary operating-point table shape of the M1/M2 27.2 driver
  against `drivers/gpu/drm/asahi/gpu-g14-queues.json` (the macOS 27.2 driver and firmware).

- `gpu-g14-values-check.py`: single words the M1/M2 27.2 driver writes (two compute-command
  words, a power-policy word, the growth reply, the scene's user buffer) against
  `drivers/gpu/drm/asahi/gpu-g14-values.json`, and the constants that name a 13.5 struct's
  size or offset against the layout `gpu-ver-layout-check.py` proves (the user buffer both
  ways: the 13.5 `Scene.user_buffer` offset and an 8-byte address macOS writes there).
- `gpu-m5-layout-check.py`: `drivers/gpu/drm/asahi/gpu-m5-layout.json` (the
  words the macOS 27.0 and 27.2 GPU drivers for the M5 Pro and Max use in the
  HW data, power policy, status B and status config objects) against
  `g17/fw/m5/initdata.rs`: the offsets in its WORDS, and the bands that move
  the 27.0 power policy and status config to 27.2.

- `gpu-image-check.py`: `drivers/gpu/drm/asahi/gpu-fw-images.json` (per
  firmware build, GPU image, role and silicon revision member, the loaded
  segments of the firmware image: offset from the first segment and size,
  read from the image's own segment headers) against every driver block that
  writes a firmware TEXT size: the g16 `FwLayout`s, the m3 `Layout`s and the
  qualified `FirmwareBuild`s. TEXT size = the first segment, DATA size = the
  span of the rest, segment VAs = `UPPER` + each offset; a two-role firmware
  (primary then secondary) has the sums. A block that inherits fields with
  `..BASE` is resolved, and `--list` fails on a block with a literal
  text_size that no binding covers. The facts file also holds the builds and
  images no driver block pins yet (13.x through 27.3 beta, G13 to G18), so a
  new board's sizes are read from it, not measured.

  `nub_identities` pairs the 27.2 boot loader's UUID and TEXT size with the
  normalized TEXT SHA-256 for G14D (T6022), G15D (T6032) and G15C (T6034
  shares the T6031 image). The checker verifies primary member coverage
  and sizes against the segments. To reproduce each digest locally with
  `tools/asahi/agx-firmware-digest.py --zero`, use the G15C b000
  `BOOT_FILLED_B000` ranges in `g16/hw.rs`. Keep the first two header
  ranges fixed and shift the other 43 by the member's `gkts` minus the
  G15C b000 GKTS offset. CI has no firmware inputs. These identities
  describe the images only and do not enable GPU startup.

## Adding a release

`facts-update.py FACTS FRAGMENT` merges the facts an ingest emits for a new
build. A build with the same values as an earlier one is recorded as the same
interface (`also` for ANE/AVE, `same_as` for the GPU, the interface's `builds`
for DCP); new values are appended; a fragment that changes a released build
is refused (exit 2) and nothing is written. Run the generator's `--check`
after a merge: a new interface fails it until the driver table follows.

## IPSW sweep

`ipsw-sweep.json` is the result of running the whole chain (ingest, facts
merge, every generator check) on every macOS release the drivers support:
12.3 to 27.3 beta 1, 14 builds, from Apple's restore images, full OTAs (14.7+)
and debug kits. It records the value the ingest computed for each firmware
identity constant the drivers ship (DCP/PMP UUIDs, AVE CRCs, GPU digests, ANE
pins), the DCP method tags of each build, and the GPU allocation tables and
version words per build and chip. Each row names the builds it was computed
from and its verdict, so the file is its own report.

`ipsw-sweep-check.py` (suite `fwabi-ipsw-sweep`) re-reads the constants from
the tree. It fails when a swept constant changes value, a DCP method table
names a tag that is not a method of a build it serves, or a matched GPU
allocation table or version word equals no computed one. A constant the
sweep has not seen, or a changed per-board loaded-image GPU digest (the
`LOADED` verdict: iBoot-written board values are hashed, so no restore image
reproduces it), is a warning; `--strict` makes warnings fail. Refresh the
file with the private sweep after a release; do not hand-edit it.

The suite runs strict, so a firmware pin cannot land without its sweep row:
a new AVE CRC, ANE code pin or GPU digest with no row fails. It also fails
when inventory.py lists an identity pin (UUID, AVE build key, ANE code pin,
GPU build) that the check does not read, so a pin written in a spelling the
check misses cannot skip the sweep. A pin PR re-exports `ipsw-sweep.json` in
the same PR. Its host-tests run must also postdate the last change to this
directory on main: linux#5032 merged on a run older than the check itself.

## Inventory

`inventory.py [--aura DIR] [--out FILE]` lists every firmware-version-dependent
table in the kernel (and an aura checkout) with its file and line, marked
GENERATED (a generator --check binds it), COMPUTED (fwabi computes it, the
driver still carries a hand copy), PLANNED (no stage yet, owner named) or
CANNOT (not in a restore image, reason named). GENERATED comes from the
generators' own bindings and from the identity constants (DCP/PMP UUIDs,
GPU digests, AVE keys) that `ipsw-sweep-check.py` binds: the sweep computed
exactly the tree's value from the build it names (MATCH). Per-board
loaded-image digests only warn there, so they stay COMPUTED. For aura, these are the `fw_versions[]` rows
whose release aura's `tools/fwabi/aura_fw_gen.py` checks against the restore
image's iBoot string, and the GPU/display handoff rows that its DCP pin and
GPU digest checks prove, each only while that check passes. In the handoff
files a release in a comment, a log string or a profile name is no row, and
a switch case, a comparison or a release a profile merely admits is CANNOT
(input `none`: behaviour, not a firmware value). `--aura` imports and runs
that checkout's `aura_fw_gen.py`, so point it only at a checkout you trust.

The PMP inventory gives each explicit SRAM backup range its own row.
`pmp-window-check.py` compares the two M4 profiles and the A18 Pro profile
with `pmp-windows.json`. Each pair gives the data offset and length in bytes.
The A18 Pro uses a fixed fallback. All three images must match its start
and length. For both M4 profiles the 25G83 fallback
length still covers 26B123 and 26B131. The data starts one page later
on both releases, so the check requires the firmware offset path and
rejects a fixed `apple,sram-keep` in those device trees. The loader may
still supply a range for the running image.

The inventory is not committed: every PR that moved a row conflicted on a
committed copy. Print it with `inventory.py --aura <aura main checkout>` (or
write it with `--out FILE`; `INVENTORY.md` here is git-ignored). Its rows come
from the generators' own bindings, whose `--check` suites fail on a stale table,
and `inventory-tests.py` (suite `fwabi-inventory`) fails when a generator binding
is not seen or a rule stops matching.

Each rule also names its input: `ipsw` (the restore image alone),
`kdk` (also needs the build's debug kit for kext symbols) or `live` (only a
running machine has it; exactly the CANNOT rows). The summary prints
`generated N/total, IPSW-only M/total`.

A rule is `ipsw` only after its ingest has run on restore-image inputs and
matched the earlier result. For the GPU table facts (allocation sizes, root
version word, main secondary kind) the check was a symbol-free scan of the
shipped kernelcaches against the debug-kit ingest, on 26.6.2 (25G83) and
27.2 (26B123). It covered every Mac chip with an allocation table (25G83:
G16X, G17G, G17P, G17X; 26B123: the same plus G18G) and all three facts
were equal. The values are the ones `ipsw-sweep.json` and
`gpu-fw-facts.json` already carry. Like the rest of the ingest, the scanner
reads Apple binaries and stays out of this tree; the tree keeps the facts
and the `--check` bindings.

The stages that read kext symbols (the GPU struct stage's per-version field
layouts, the AVE command layouts) need no debug kit either. The shipped
release kernelcache keeps each kext's symbol table and function starts. A
kext extracted from it is the same input as the debug kit's copy: the same
function symbols at the same offsets, and every code word equal except the
page offsets the kernelcache link rewrites and the debug kit's own call
stubs. This held for the GPU kexts the struct stage reads (G13G, G13X,
G14G, G14X on 13.5 (22G74) and 27.2 (26B123)) and for the encoder kext on
26.6.2 (25G83). The struct stage run on the extracted kexts gave the same
field layouts as the debug-kit run in every region it maps (16 regions,
4 chips).

## Sleep power-state lists

Some suspend-to-RAM profiles (`drivers/soc/apple/sleep-t*.h`) carry lists of
every PMGR power-state word: the entry saves and lowers them, and the wake
restores them. These lists are not captured from a running Mac. They are the
power-controller nodes that the SoC's pmgr dtsi gives under one PMGR
instance, and that dtsi comes from the restore image's ADT.
`sleep-dt-check.py` (suite `fwabi-sleep-dt`) checks that each bound list is
the same set, with no duplicates.

On the M2 family the same check compares eight sleep constants with the
memory-controller and error-handler nodes in the peripheral device trees.
On T8112 it checks the plane base, count and spacing. On T6020 and T6021
it checks both controller counts, the fourth controller base, the spacing
and the number of extra controllers on T6021. T6022 has two dies and no
binding to this single-die profile. These checks cover register locations.
The contents saved and restored during sleep depend on the running Mac.

The M2 Pro and Max sleep profile also saves audio clock channels. The
NCO node in `t602x-die0.dtsi` gives the register window. A channel fits
when all its registers fit, even if the window ends before the next
stride. The check compares the channel count with that capacity and
checks the compatible string and register definitions against the DT
and `drivers/clk/clk-apple-nco.c`. Only the capacity counts as a
firmware input. The clock settings and resume sequence remain outside
this check.

The profiles also name single power-state words (`#define T8112_PS_GFX
0x430`). `sleep-dt-check.py` binds each plain hex define of a `NAMED` prefix
to the power-controller labelled `ps_<name>` under that prefix's PMGR
instance (`DIE_NODE()` labels included): the value must equal the node's reg,
and a label under another instance is an error. A complete binding (T8112)
must bind every define of its prefix (T8112, T8122). T6030's PS and AON words
bind to `t6030-pmgr.dtsi` except `T6030_AON_NUB_FABRIC` and `T6030_PS_GPU_AFR`,
which have no node there; `sleep-adt-check.py` `NAMED` binds every T6030 PS
and AON word to the J514s/J516s ADT (`T6030_PS_GPU_` = the GPU power-state
block, ps-regs reg 44; a define belongs to the longest `NAMED` prefix). `VALUES` lists the defines that are values written
to a word (`T8122_PS_AUTO_IDLE`, `T6030_PS_GPU_AFR_ON/_AUTO`). T6020's west, east and AON words are
partly outside `t602x-pmgr.dtsi` (the CPU complexes and the display
sub-blocks). `sleep-adt-check.py` `NAMED` binds every T6020/T6021 word to the
restore-image ADT by name: the pmgr1 `devices` entry of that name gives a
`ps-regs` triple and a word index, and the word is at the triple's offset +
8 * index of the triple's reg (`ALIASES` maps the two defines that do not
carry the ADT's name). The data is in `sleep-adt.json` under each board's
`names`; all eight M2 Pro/Max/Ultra boards agree at 26B123 (the ps-south
words on the Max/Ultra boards only). In the inventory a bound word is
GENERATED and no longer counted in its file's CANNOT row.

T6040 uses the same `PS_` prefix for two PMGR blocks and for state values.
`NAMED` checks 13 offsets against the 26B123 ADTs for J614s, J616s and
J773s. `PS_FAB2_SOC` selects block 0. The other 12 select block 1, including
the SIO endpoints I2C0 and UART6. All three boards report `pmgr1,t6041`.
The board list keeps that binding specific to the M4 Pro sleep profile.
Wake order and the values written to those words remain outside this check.

The same three records store the AP wake IDs from the PMGR
`ap-wake-sources` property. The T6040 sleep profile unmasks every listed
source. The checker computes `t6040_wake_mask` by clearing each source bit
in the valid mask. The register layout supplies the width (eight 32-bit
words and 14 bits in the last word, as in `t6041-sleep.c`). The restore
tree supplies the enabled IDs. It cannot establish that a source wakes
the running machine.

The T6040 restore records also describe CPU slots and ATC power words.
The CPU check verifies each register and enable bit before counting slots
in cluster order. Both copies of the cluster starts and both slot arrays
must match. Use restore trees for this check. The running machine can omit
cores while leaving the remaining start bits at their physical positions.

For each ATC port, the checker takes the SOC-bank offsets by device name
in the driver's column order (CIO_USB, CIO_PCIE, CIO, PCIE, COMMON). It
checks the common array separately. The order is driver policy. MiniPMGR
words belong to a different bank and stay outside these arrays.

Where the DT lists only part of the PMGR, the list comes from the board's
restore-image ADT instead. `sleep-adt-check.py` (suite `fwabi-sleep-adt`)
binds those lists to `sleep-adt.json`, which holds per-board lists read from
the restore image:

- pmgr1 (`/arm-io/pmgr`): `ps-regs` triples (reg index, offset, mask). Each
  set bit k marks the word at offset + 8 * k. This is why T6030's lists skip
  the memory-controller domains and include 0x0-0x68: they follow the mask,
  not the device table.
- pmgr2 (`/arm-io/pmgr-child`, T8152): the 48-byte `devices` entries with
  no_ps (flag 0x10) clear, split by the block in the top byte of the PS word,
  without the CPU core domains.

- pmgr1 without `ps-regs` (T8140, T8142, T6050): `devices` in the pmgr2 form.
  These lists (`ADT_WORDS`) carry some no_ps words and leave others out, so
  the rule is: every word of a list is in the ADT, and every OS-managed word
  of the ADT is in the list. T6050's lists plus the driver's `t6050_no_ps`
  table must be the ADT's words without the cores. Three words the 26B123 ADT
  has no device for (two on T8140, one on T6050) are named in `KNOWN`.

T8132 (both lists) and T8122 (its `ps-aon` list) carry no list: the driver
reads every word the running board's ADT marks in `ps-regs` at the probe, from
the copy aura keeps in the `/reserved-memory` phram node labelled `adt`. The
tree iBoot hands over leaves out the blocks a board doesn't have (J773g on
27.2: 123 of the restore image's 158 `ps` words, 18 of its 20 `ps-aon` words),
which no SoC-wide list can follow. `ADT_PROFILES` names those profiles: their
headers must carry no such list. For each profile the checker takes the board
names from the Apple DTB Makefile and requires a matching PMGR record in
`sleep-adt.json` for each board. It also checks any additional restore records
for that PMGR. Each required list must be nonempty and free of duplicate
offsets, just as the driver requires when it reads the live tree. The live
and restore lists can differ.

Regenerate with `sleep-adt-check.py --from-adt --build BUILD DeviceTree.bin...`
using the im4p payloads (`ipsw extract --dtree`, then `ipsw img4 im4p
extract`). Start from the pinned release, then add a later build for boards it
does not carry. A bound list must equal every named board's list. Other boards
of the same SoC that differ are printed as notes: a SoC-wide profile is not
proven on them.

For the shared M2 Pro and Max sleep table, the same command generates
the `sleep_words` field on the eight T602x boards. It lists the locations
in the main, east, always-on and GPU banks. The bank index and offset
of every entry in `t6020_ps_words` must match, with no duplicates. The
Ultra boards check those shared locations only. The extra south bank,
the power-off flags and the order of operations are outside this check.

## A new SoC

The goal is that support for a new SoC or board starts from its restore image.
Every fact a driver or aura needs falls in one of three bins:

1. **Live ADT at boot.** iBoot adds or resizes these ADT fields on the user's
   own Mac. List them by comparing the restore-image ADT with a live ADT of
   the same release from the nearest sibling in aurora-silicon/adt-collection:
   a property whose size or value differs is iBoot-filled. At 27.2 on T6030, T6031 and T6041 the set
   was the atc-phyN tunables, the sgx power model and perf-states, the
   usb-drdN DRD lists, DART dapf, pmgr voltage-states, mcc, pci-bridgeN, acioN,
   the CPU frequencies and the nub `pre-loaded` flags. These need no
   precompute. Each one needs a reader in aura or the kernel that copies it at
   boot, keyed on the block's compatible or the DT reg-names, never on a board
   node path. A field without a reader is a bug to file, not a trace to take.
2. **Computed from the restore image.** Everything else: the image ADT (nodes,
   regs, IRQs, MSI layout, DART IRQs checked by the in-ADT pairing and
   die-offset rules), the kernelcache name scan (which ADT names a driver
   reads; a lower bound, since names built at run time are missed) and these
   generators (firmware identities, digests, CRCs, tables). Before a new
   method is trusted on a new SoC, prove it against an oracle on hardware we
   own.
3. **Behaviour.** Code paths, not data: bring-up order, quirk sets and
   coprocessor sequences. Infer what is possible and reduce the rest to the
   smallest proof row, ideally one boot that covers several of them.

## DCP payload sizes

`dcp-push-sizes.py BUILD` is the size half of the DCP check. It needs a build
directory that compiled `drivers/gpu/drm/apple/iomfb_v27.o` (arm64,
`CONFIG_DRM_APPLE`). It preprocesses that file with the build's own command
line, records every `dcp_push()`/`dcp_push_try()` call site (method handle,
constant input and output length, source line) in an ELF section, compiles
it, and compares each call of a 27.2 table method with the firmware's sizes
in `dcp-fw-facts.json`. No kernel change and no hardware are needed.

Current run (27.2 facts, 46 call sites): 43 agree. The three that do not:

- Three `dcpep_swap_submit` (A458) calls with the 7472-byte
  `dcp_swap_submit_req_v27_a407`: these run only with the J714s A407 table
  (`dcp->v27_a407`), not the 27.2 table, so the comparison does not apply.

### Every interface with a method table

`--source` picks the interface's object, `--interface` its facts and
`--table` its method table:

| Source | Interface (builds) | Table | Call sites |
|---|---|---|---|
| `iomfb_v12_3.c` | 12.3 (21E230) | `dcp_methods` | 24: 16 ok, 8 no-fact |
| `iomfb_v13_3.c` | 13.5 (22G74) | `dcp_methods` | 25: 17 ok, 8 no-fact |
| `iomfb_v14_7_tpl.c` | 14.7 (23H124, 23J30, 23J220) | `dcp_methods` | 24: 18 ok, 5 no-fact, 1 not-compiled |
| `iomfb_v26_6_desktop.c` | 26.6.2 (25F84, 25G76, 25G83) | `dcp_methods` | 31: 31 ok |
| `dcp.c` `--only dcp-peer-v26_6.inc` | 26.6.2 | `dcp_methods` (`--table-source iomfb_v26_6_desktop.c`) | 27: 25 ok, 2 not-in-table (the peer helpers' own push, tag set at run time) |
| `dcp.c` `--only 'dcp-peer-*v27.inc'` | 27.2 (`--tag-table dcp_methods_27_0`); 27.0 (no `--tag-table`: `iomfb_v27_tag()` sends 27.0 tags unchanged) | `dcp_methods_27_2` / `_0` (`--table-source iomfb_v27.c`) | 38: 27.2 33 ok, 4 not-in-table (3 run-time tags, the helper's own push), 1 no-fact (the J714s A407 entry, sent as written; 27.2 has no A407); 27.0 34 ok, 4 not-in-table |
| `iomfb_h17p.c` | 26.6.2-h17p (25F84, 25G76, 25G83) | `dcp_methods` | 45: 32 ok, 11 not-in-table, 2 not-compiled |
| `iomfb_v27.c` | 27.0 (26A428) | `dcp_methods_27_0` | 46: 42 ok, 3 MISMATCH (the same three swap submissions), 1 not-in-table |
| `iomfb_v27.c` | 27.2 (26B123, 26B131) | `dcp_methods_27_2` | 46: 43 ok, 3 MISMATCH (above) |
| `iomfb_v27.c` | 27.3 (26C5035r) | `dcp_methods_27_3` | 46: 19 ok, 27 not-in-table |

- A call through a method entry of its own (`.tag = { 'A', '4', '0', '6' }`,
  or filled in by `iomfb_v27_tag()`) or a peer helper with a literal tag
  (`dcp_peer_call()`, `dcp_peer_video_call()`, ...) is compared by that tag.
  The 27.x peer code writes 27.0 tags; `--tag-table dcp_methods_27_0` maps
  the renumbered ones (recorded as `~Annn`: filled in by `iomfb_v27_tag()` or
  passed to a renumbering peer helper) to the engine table, as
  `iomfb_v27_tag()` does. An entry declared with a character tag is sent as
  written and compared as written. On 27.3 the peer
  methods are not in the table (37 of 38 not-in-table), so the driver
  refuses them there.
- no-fact: the 12.x/13.x kernel scan cannot bound the payload of some
  methods (39 of 171 in 12.3, 45 of 192 in 13.5); the facts list them with
  null sizes rather than guess, so the method-table check still covers them.
- not-compiled: the call sits in a function the compiler drops, so it is not
  in the object; it is listed on stderr, never compared. A call whose
  enclosing function the object does define but whose record is missing is a
  read-back error, not not-compiled. On 26.6.2-h17p the two are
  `iomfb_last_client_close()` and `iomfb_abort_swaps_dcp()`.
- The SoC display driver of H17P (A18 Pro) numbers its SoC methods
  differently from every other SoC (its A030 is the others' A033, and so on
  through A041). An interface's methods are therefore the union of the other
  SoCs' sets and the family set; H17P has its own interfaces (`-h17p`, with
  `"soc": "H17P"`), and `iomfb_h17p.c` uses 26.6.2-h17p. A build is in one
  interface per SoC group, so 25F84, 25G76 and 25G83 are in both 26.6.2 and
  26.6.2-h17p, and the 27.x builds are in 27.0-h17p, 27.2-h17p and 27.3-h17p
  as well.
  Checked against those, the shared 27.x tables put five SoC calls on
  different H17P methods: `dcpep_setup_video_limits` (A027),
  `dcpep_pipe_cfg_031` (A033), `dcpep_dfb_query` (A035), `dcpep_get_dfb_info`
  (A036) and `dcpep_get_dfb_compression_info` (A037). (The swap submit
  MISMATCH there, driver 7472 against 4084, is the same one as on the
  default 27.0/27.2 interfaces, not a sixth difference.) On 27.2 the H17P
  DCP runs `dcp_methods_27_2_h17p` instead: the 27.2 table with those five
  methods on their H17P tags (three lower). `dcp-fw-gen.py` binds it to
  27.2-h17p and, through `SHAPE_BASES`, checks that every method has the
  request and reply sizes of its `dcp_methods_27_2` tag in 27.2. The five
  old tags have other sizes on H17P, so the check tells a missed
  renumbering apart. On other firmware T8140 stays on its pinned H17P
  backend.
