#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# apple-dt-check.sh BASE HEAD WORKDIR: run CHECK_DTBS on the Apple device trees at BASE and at HEAD
# and fail when HEAD has a warning BASE does not. Every Apple DTB is first compiled without schema
# checks at both revisions; only the DTBs whose compiled bytes differ (with their firmware-profile
# variant family, which shares one name in the report) are then validated, since an identical DTB
# against identical bindings gives identical warnings. A change to the bindings, scripts/ or the
# top Makefile, or a DTB build failure, validates every Apple DTB as before. Also runs dt_binding_check on every binding HEAD
# changes. Phandle values in the messages are masked, so renumbering is not a new warning, and so
# is the pattern list of a "does not match any of the regexes" message, which grows with every
# vendor prefix the bindings add. Upstream dtschema's chosen.yaml sets additionalProperties: false,
# so properties documented in in-tree bindings/chosen/*.yaml are subtracted from "chosen: ...
# do(es) not match any of the regexes:" lines emitted by http://devicetree.org/schemas/chosen.yaml#
# while preserving warnings from any other schema, warnings for any undocumented properties, and
# all schema type/value checks. A firmware-profile variant (a .dts that includes another board's
# .dts, such as t8122-j613-25g83) is reported under its base board's name, so the base's existing
# warnings are not new warnings of the variant; anything the variant adds still is.
# Needs dtschema (dt-validate), clang/lld (LLVM=1), flex, bison, python3. Prints a summary.
set -u
BASE=$1 HEAD=$2 W=$3
export ARCH=arm64 LLVM=1
# sort and comm must agree on the order: some UTF-8 locales collate these lines differently.
export LC_ALL=C
mkdir -p "$W"
# Absolute: kbuild resolves a relative O= against the -C tree, not the caller's directory.
W=$(cd "$W" && pwd)
filter_documented_chosen() { # chosen_bindings_dir
	python3 -c '
import glob, os, re, sys

CHOSEN_SCHEMA_ID = "http://devicetree.org/schemas/chosen.yaml#"

def get_yaml_loader():
	try:
		import yaml
		return yaml.safe_load
	except ImportError:
		pass
	try:
		from ruamel.yaml import YAML
		loader = YAML(typ="safe")
		return loader.load
	except ImportError:
		sys.stderr.write(
			"apple-dt-check.sh: neither PyYAML nor ruamel.yaml is available "
			"to parse bindings/chosen/*.yaml\n"
		)
		sys.exit(1)

load_yaml = get_yaml_loader()
chosen_dir = sys.argv[1]
documented = set()
for path in sorted(glob.glob(os.path.join(chosen_dir, "*.yaml"))):
	with open(path, encoding="utf-8") as f:
		doc = load_yaml(f)
	if not isinstance(doc, dict):
		continue
	props = doc.get("properties")
	if not isinstance(props, dict):
		continue
	for key, val in props.items():
		if isinstance(key, str) and not key.startswith("$") and val is not False:
			documented.add(key)

pat = re.compile(
	r"^(?P<prefix>[^\s\n][^\n]*\.dtb: chosen: )"
	r"(?P<props>\x27[^\x27]+\x27(?:, \x27[^\x27]+\x27)*)"
	r" (?:does|do) not match any of the regexes:(?P<tail>.*)$"
)
inline_schema_re = re.compile(r"\s+from schema \$id:\s*(\S+)\s*$")
hint_line_re = re.compile(r"^[ \t]+hint: ")
schema_line_re = re.compile(r"^[ \t]+from schema \$id:\s*(\S+)\s*$")

lines = sys.stdin.readlines()
i = 0
n = len(lines)
while i < n:
	raw = lines[i]
	line = raw.rstrip("\r\n")
	m = pat.match(line)
	if not m:
		sys.stdout.write(raw)
		i += 1
		continue

	cont = []
	schema_id = None
	m_inline = inline_schema_re.search(m.group("tail"))
	if m_inline:
		schema_id = m_inline.group(1)
		i += 1
	else:
		j = i + 1
		while j < n and hint_line_re.match(lines[j]):
			cont.append(lines[j])
			j += 1
		if j < n:
			m_schema = schema_line_re.match(lines[j].rstrip("\r\n"))
			if m_schema:
				schema_id = m_schema.group(1)
				cont.append(lines[j])
				j += 1
		i = j

	if schema_id is None or schema_id.removesuffix("#") != CHOSEN_SCHEMA_ID.removesuffix("#"):
		sys.stdout.write(raw)
		for c in cont:
			sys.stdout.write(c)
		continue

	props = re.findall(r"\x27([^\x27]+)\x27", m.group("props"))
	remaining = [p for p in props if p not in documented]
	if not remaining:
		continue
	verb = "does" if len(remaining) == 1 else "do"
	joined = ", ".join(f"\x27{p}\x27" for p in remaining)
	prefix = m.group("prefix")
	tail = m.group("tail")
	sys.stdout.write(f"{prefix}{joined} {verb} not match any of the regexes:{tail}\n")
	for c in cont:
		sys.stdout.write(c)
' "$1"
}
extract_warnings() { # src_dir out_dir log_file out_warn tag
	local t=$1 o=$2 log=$3 out=$4 tag=$5
	local filtered=$W/$tag.filtered.log
	rm -f "$filtered" "$out"
	if ! filter_documented_chosen "$t/Documentation/devicetree/bindings/chosen" < "$log" > "$filtered"; then
		rm -f "$filtered" "$out"
		echo "apple-dt-check.sh: $tag: failed to filter documented /chosen warnings" >&2
		filter_failed=1
		return 1
	fi
	local variants; variants=$(cd "$t/arch/arm64/boot/dts" &&
		grep -l '^#include "[^"]*\.dts"' apple/*.dts 2>/dev/null | while read -r v; do
			sed -nE 's#^\#include "([^"]*)\.dts".*#s|^'"${v%.dts}"'\\.dtb: |apple/\1.dtb: |;#p' "$v" | head -1
		done)
	grep -E '\.dtb: |[Ww]arning|rror' "$filtered" | grep -v '^  ' |
		sed -E "s#$t/##g; s#$o/##g" |
		sed -E "s#arch/arm64/boot/dts/##; $variants" | sed -E 's#^apple/#arch/arm64/boot/dts/apple/#' |
		perl -pe 's{(\[\[[^:]*?\]\])}{(my $x = $1) =~ s/\d+/N/g; $x}ge; s{(?:^|(?<=[\s\[(=]))b\x27(?:\\.|[^\x27])*\x27}{b\x27N\x27}g; s{( not match any of the regexes): .*}{$1: ...}' |
		sort -u > "$out"
	local ps=("${PIPESTATUS[@]}")
	if [ "${ps[0]}" -gt 1 ] || [ "${ps[1]}" -gt 1 ] || [ "${ps[2]}" -ne 0 ] || [ "${ps[3]}" -ne 0 ] || [ "${ps[4]}" -ne 0 ] || [ "${ps[5]}" -ne 0 ] || [ "${ps[6]}" -ne 0 ]; then
		rm -f "$out"
		echo "apple-dt-check.sh: $tag: warning extraction pipeline failed (status: ${ps[*]})" >&2
		filter_failed=1
		return 1
	fi
	# One line per undocumented property, so documenting one of a node's properties does not
	# turn that node's remaining ones into a "new" warning.
	python3 -c '
import re, sys
pat = re.compile(r"^(.*?: )(\x27[^\x27]+\x27(?:, \x27[^\x27]+\x27)*) do(?:es)? not match any of the regexes:(.*)$")
for line in open(sys.argv[1]):
	line = line.rstrip("\n")
	m = pat.match(line)
	if not m:
		print(line)
		continue
	prefix, props, tail = m.groups()
	for prop in re.findall(r"\x27[^\x27]+\x27", props):
		print(prefix + prop + " does not match any of the regexes:" + tail)
' "$out" | sort -u > "$out.split"
	local sp=("${PIPESTATUS[@]}")
	if [ "${sp[0]}" -ne 0 ] || [ "${sp[1]}" -ne 0 ]; then
		rm -f "$out" "$out.split"
		echo "apple-dt-check.sh: $tag: splitting property warnings failed" >&2
		filter_failed=1
		return 1
	fi
	mv "$out.split" "$out"
}
SETUP_FAILED=100   # prepare()'s own status for a failed checkout or defconfig; make's errors are 1 or 2
# make -k: one DTB that fails to build must not stop the others being built and validated, or their
# warnings would be missing on that side and show up as new (or removed) on the other.
prepare() { # rev tag: check REV out and compile every Apple DTB without schema checks; 0, 1 (a DTB failed) or SETUP_FAILED
	local t=$W/src-$2 o=$W/out-$2
	git worktree add -q --detach "$t" "$1" || return $SETUP_FAILED
	make -s -C "$t" O="$o" defconfig >/dev/null || return $SETUP_FAILED
	(cd "$t/arch/arm64/boot/dts" && ls apple/*.dts | sed 's/dts$/dtb/') > "$W/$2.dtbs"
	make -k -C "$t" O="$o" -j"$(nproc)" -Otarget $(cat "$W/$2.dtbs") > "$W/$2.build.log" 2>&1
	local rc=$?
	(cd "$o/arch/arm64/boot/dts" && while read -r d; do [ -f "$d" ] && sha256sum "$d"; done < "$W/$2.dtbs") > "$W/$2.sums"
	[ "$rc" -eq 0 ] || rc=1
	return $rc
}
family() { # tag: "dtb key" lines; a variant (a .dts including another board's .dts) keys to that board
	(cd "$W/src-$1/arch/arm64/boot/dts" && for v in apple/*.dts; do
		b=$(sed -nE 's#^\#include "([^"]*)\.dts".*#apple/\1#p' "$v" | head -1)
		echo "${v%.dts}.dtb ${b:-${v%.dts}}.dtb"
	done)
}
warnings() { # tag dtb...: CHECK_DTBS on the given DTBs of an already prepared tree
	local tag=$1; shift
	local t=$W/src-$tag o=$W/out-$tag
	filter_failed=0
	rm -f "$W/$tag.warn" "$W/$tag.filtered.log"
	# The first pass's log carries dtc's own warnings for every DTB (as the full check did);
	# the CHECK_DTBS pass adds the schema warnings of the selected ones.
	cp "$W/$tag.build.log" "$W/$tag.log"
	local rc=0
	if [ $# -gt 0 ]; then
		make -k -C "$t" O="$o" -j"$(nproc)" -Otarget CHECK_DTBS=y "$@" >> "$W/$tag.log" 2>&1
		rc=$?
	fi
	extract_warnings "$t" "$o" "$W/$tag.log" "$W/$tag.warn" "$tag" || return 1
	echo "$tag: make rc=$rc, $(wc -l < "$W/$tag.warn") warning lines, $# of $(wc -l < "$W/$tag.dtbs") DTBs checked"
	return $rc
}
cleanup() {
	git worktree remove --force "$W/src-base" 2>/dev/null || true
}
trap cleanup EXIT
fail=0
filter_failed=0
prepare "$BASE" base; bprc=$?
prepare "$HEAD" head; hprc=$?
if [ "$hprc" -eq $SETUP_FAILED ]; then
	echo "apple-dt-check.sh: HEAD $HEAD could not be checked out or configured" >&2
	exit 1
fi
all=0
if [ "$bprc" -ne 0 ] || [ "$hprc" -ne 0 ]; then
	all=1; echo "a DTB build failed at BASE or HEAD: checking every DTB"
elif [ -n "$(git diff --name-only "$BASE" "$HEAD" -- Documentation/devicetree/bindings scripts \
	     ':(glob)**/Makefile*' ':(glob)**/Kbuild*')" ]; then
	# A Makefile can change DTC_FLAGS or the checker flags without changing a DTB's bytes.
	all=1; echo "bindings, scripts/ or a Makefile changed: checking every DTB"
elif [ "$(wc -l < "$W/base.sums")" -ne "$(wc -l < "$W/base.dtbs")" ] ||
     [ "$(wc -l < "$W/head.sums")" -ne "$(wc -l < "$W/head.dtbs")" ]; then
	all=1; echo "a listed DTB was not built: checking every DTB"
fi
if [ "$all" -eq 1 ]; then
	sel_base=$(cat "$W/base.dtbs" 2>/dev/null); sel_head=$(cat "$W/head.dtbs")
else
	# DTBs whose bytes differ or that exist on one side only, widened to their whole family.
	changed=$(sort "$W/base.sums" "$W/head.sums" | uniq -u | awk '{ print $2 }' | sort -u)
	{ family base; family head; } | sort -u > "$W/family"
	keys=$(for d in $changed; do awk -v d="$d" '$1 == d { print $2 }' "$W/family"; done | sort -u)
	sel=$(for k in $keys; do awk -v k="$k" '$2 == k { print $1 }' "$W/family"; done | sort -u)
	sel_base=$(echo "$sel" | grep -Fxf "$W/base.dtbs" || true)
	sel_head=$(echo "$sel" | grep -Fxf "$W/head.dtbs" || true)
	echo "DTBs changed by the diff: $(echo $changed | wc -w); checking $(echo $sel | wc -w) with their families"
fi
if [ "$bprc" -eq $SETUP_FAILED ]; then
	# No list to compare against: every HEAD warning counts as new.
	echo "BASE $BASE could not be checked out or configured"
	: > "$W/base.warn"
	fail=1
else
	warnings base $sel_base; brc=$?
	if [ "$filter_failed" -ne 0 ]; then
		echo "apple-dt-check.sh: BASE $BASE warning filtering failed" >&2
		exit 1
	fi
	if [ "$brc" -ne 0 ]; then
		echo "base build failed (its warnings still count)"
	fi
fi
filter_failed=0
warnings head $sel_head; hrc=$?
if [ "$filter_failed" -ne 0 ]; then
	echo "apple-dt-check.sh: HEAD $HEAD warning filtering failed" >&2
	exit 1
fi
[ "$hprc" -eq 0 ] || hrc=$hprc
comm -13 "$W/base.warn" "$W/head.warn" > "$W/new.warn"
# A family none of whose DTBs built at BASE has nothing to compare against: its HEAD warnings are
# listed but not counted as new, so a change that repairs a broken board is not failed for that
# board's existing warnings. Warnings carry the family's name, not the DTB's, so a family that
# only partly built at BASE is still compared: a new warning there may come from a member that
# did build. HEAD build failures still fail the check below.
if [ -s "$W/base.dtbs" ] && [ -s "$W/base.sums" ]; then
	awk '{ print $2 }' "$W/base.sums" | sort > "$W/base.built"
	unbuilt=$(sort "$W/base.dtbs" | comm -23 - "$W/base.built")
	if [ -n "$unbuilt" ]; then
		[ -s "$W/family" ] || { family base; family head; } | sort -u > "$W/family"
		# Family keys with at least one BASE DTB, and those with at least one built BASE DTB.
		awk 'FILENAME == ARGV[1] { listed[$1] = 1; next } FILENAME == ARGV[2] { built[$1] = 1; next }
		     ($1 in listed) { fam[$2] = 1; if ($1 in built) ok[$2] = 1 }
		     END { for (k in fam) if (!(k in ok)) print k }' \
			"$W/base.dtbs" "$W/base.built" "$W/family" | sort -u > "$W/unbuilt.families"
		sed 's#^#arch/arm64/boot/dts/#; s#$#: #' "$W/unbuilt.families" > "$W/unbuilt.prefix"
		if [ -s "$W/unbuilt.prefix" ]; then
			grep -F -f "$W/unbuilt.prefix" "$W/new.warn" > "$W/uncompared.warn" || true
			grep -v -F -f "$W/unbuilt.prefix" "$W/new.warn" > "$W/new.warn.cmp" || true
			mv "$W/new.warn.cmp" "$W/new.warn"
		else
			: > "$W/uncompared.warn"
		fi
		echo "did not build at BASE: $(echo $unbuilt); families not compared: $(echo $(cat "$W/unbuilt.families")) ($(wc -l < "$W/uncompared.warn") lines)"
	fi
fi
comm -23 "$W/base.warn" "$W/head.warn" > "$W/gone.warn"
echo "new warnings: $(wc -l < "$W/new.warn"), removed: $(wc -l < "$W/gone.warn")"
[ $hrc = 0 ] || { echo "HEAD device trees do not build"; fail=1; }
if [ -s "$W/new.warn" ]; then echo "--- new CHECK_DTBS warnings"; cat "$W/new.warn"; fail=1; fi
b=$(git diff --name-only --diff-filter=AM "$BASE" "$HEAD" -- 'Documentation/devicetree/bindings/*.yaml')
for f in $b; do
	if make -s -C "$W/src-head" O="$W/out-head" dt_binding_check DT_SCHEMA_FILES="${f#Documentation/devicetree/bindings/}" > "$W/binding.log" 2>&1 &&
	   ! grep -qE 'warning|error' "$W/binding.log"; then
		echo "binding ok: $f"
	else
		echo "--- binding check failed: $f"; cat "$W/binding.log"; fail=1
	fi
done
exit $fail
