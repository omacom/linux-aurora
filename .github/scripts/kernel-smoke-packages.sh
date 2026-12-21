#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Check both the staged release and the copy downloaded by the smoke gate.
set -euo pipefail
cd "$1"
base=$2
release=$(cat kernel.release)
shopt -s nullglob
runtime=("$base"-[0-9]*.pkg.tar.zst)
headers=("$base"-headers-[0-9]*.pkg.tar.zst)
if (( ${#runtime[@]} != 1 || ${#headers[@]} != 1 )); then
	echo "::error::expected one $base runtime and one $base-headers package"
	exit 1
fi
version=${runtime[0]#"$base"-}
if [[ ${headers[0]} != "$base-headers-$version" ]]; then
	echo "::error::runtime and headers have different package versions or architectures"
	exit 1
fi

expected=(kernel.release source.commit "Image-$release.gz" "modules-$release.tar.zst"
	  "dtbs-$release.tar.zst" "config-$release" "System.map-$release"
	  "module-signing-cert-$release.der" "${runtime[0]}" "${headers[0]}")
if grep -qx 'CONFIG_EFI_ZBOOT=y' "config-$release" &&
   grep -qx 'CONFIG_KERNEL_ZSTD=y' "config-$release"; then
	expected+=("zboot-$release.efi")
fi
printf 'Required release asset: %s\n' "${expected[@]}"
for file in "${expected[@]}"; do
	if [[ ! -f $file || ! -s $file ]]; then
		echo "::error::missing or empty release asset: $file"
		exit 1
	fi
	checksum=$(sha256sum -- "$file")
	if ! grep -Fxq -- "$checksum" SHA256SUMS; then
		echo "::error::missing or incorrect checksum for $file"
		exit 1
	fi
done
