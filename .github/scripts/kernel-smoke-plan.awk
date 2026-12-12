# SPDX-License-Identifier: GPL-2.0-only
# Keep the registration collisions covered by the expected-failure list in
# the same guest and in modules.order order. Give the longest KUnit module
# its own guest so unrelated loads stay off the critical path.
BEGIN {
	for (i = 0; i < shards; i++) {
		file = out "/modules." i
		printf "%s", "" > file
		close(file)
	}
}
function load_group(path) {
	if (path ~ /\/net\/6lowpan\/nhc_/) return "lowpan"
	if (path ~ /\/(snd-soc-)?uda1342\.ko/) return "uda1342"
	return ""
}
NF {
	if (shards == 1) {
		shard = 0
	} else if ($0 ~ /\/raid6_kunit\.ko/) {
		shard = 0
	} else {
		shard = 1 + (next_shard++ % (shards - 1))
		group = load_group($0)
		if (group != "") {
			if (!(group in groups)) groups[group] = shard
			shard = groups[group]
		}
	}
	print > (out "/modules." shard)
}
