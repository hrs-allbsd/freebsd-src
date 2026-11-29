# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

vdisk_setup()
{
	geom=$(atf_config_get vdisk_geom /sbin/geom)
	mkimg=$(atf_config_get vdisk_mkimg /usr/bin/mkimg)
}

vdisk_md()
{
	local md image=$1 suffix=$2

	shift 2
	md=$(mdconfig -a -t vnode -f "$PWD/$image" "$@") ||
	    atf_fail "Could not attach the test image"
	echo "$md $suffix" >> md.units
	echo "$md"
}

vdisk_cleanup()
{
	local md suffix result

	vdisk_setup
	[ -f md.units ] || return 0
	result=0
	while read -r md suffix; do
		if [ -c "/dev/${md}.${suffix}" ]; then
			"$geom" vdisk detach "${md}.${suffix}" || result=1
		fi
		mdconfig -d -u "$md" || result=1
	done < md.units
	return "$result"
}

atf_test_case fixed_vhd cleanup
fixed_vhd_head()
{
	atf_set descr "Expose a fixed-size VHD as a read-only disk with GPT"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg gpart diskinfo"
}
fixed_vhd_body()
{
	local before md out size

	vdisk_setup
	printf 'VDISK partition payload\n' > payload
	atf_check truncate -s 2m payload
	atf_check -o save:sector head -c 512 payload
	atf_check "$mkimg" -s gpt -f vhdf -p freebsd-ufs:=payload -o image
	before=$(sha256 -q image)
	md=$(vdisk_md image vhd -o readonly) || atf_fail "mdconfig failed"
	out="${md}.vhd"
	atf_check test ! -c "/dev/$out"
	atf_check "$geom" vdisk attach "/dev/$md"
	atf_check -o match:"$out[[:space:]]+GPT" gpart show -p "$out"
	atf_check -o match:"${out}p1[[:space:]]+freebsd-ufs" gpart show -p "$out"
	size=$(stat -f %z image)
	atf_check_equal "$((size - 512))" "$(diskinfo "/dev/$out" | awk '{print $3}')"
	atf_check -o file:sector dd if="/dev/${out}p1" bs=512 count=1 status=none
	atf_check -s not-exit:0 -e match:'Read-only file system' \
	    dd if=sector of="/dev/$out" bs=512 count=1 status=none
	atf_check_equal "$before" "$(sha256 -q image)"

	atf_check -s not-exit:0 -e match:'open VDISK provider' \
	    sh -c 'exec 3<"$1"; "$2" vdisk detach "$3"' sh "/dev/$out" "$geom" "$out"
	atf_check "$geom" vdisk detach "$out"
	atf_check -s not-exit:0 -e ignore gpart show "$out"
}
fixed_vhd_cleanup()
{
	vdisk_cleanup
}

atf_test_case writable_fixed_vhd cleanup
writable_fixed_vhd_head()
{
	atf_set descr "Write GPT to a fixed VHD and reopen it with its footer intact"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg gpart"
}
writable_fixed_vhd_body()
{
	local md out

	vdisk_setup
	atf_check "$mkimg" -f vhdf -c 16M -o image
	atf_check -o save:footer tail -c 512 image
	md=$(vdisk_md image vhd) || atf_fail "mdconfig failed"
	out="$md.vhd"
	atf_check -s not-exit:0 -o ignore -e ignore \
	    "$geom" vdisk attach -w "$md"
	atf_check test ! -c "/dev/$out"
	atf_check "$geom" vdisk attach "$md"
	atf_check -o ignore gpart create -s GPT "$out"
	atf_check -o ignore gpart add -t freebsd-ufs -s 8M "$out"
	printf 'VDISK writable partition\n' > payload
	atf_check truncate -s 512 payload
	atf_check dd if=payload of="/dev/${out}p1" bs=512 count=1 status=none
	atf_check "$geom" vdisk detach "$out"
	atf_check mdconfig -d -u "$md"
	atf_check rm md.units
	atf_check -o file:footer tail -c 512 image

	md=$(vdisk_md image vhd -o readonly) || atf_fail "mdconfig failed"
	out="$md.vhd"
	atf_check "$geom" vdisk attach "$md"
	atf_check -s not-exit:0 -e match:'Read-only file system' \
	    dd if=/dev/zero of="/dev/$out" bs=512 count=1 status=none
	atf_check -o match:"$out[[:space:]]+GPT" gpart show -p "$out"
	atf_check -o match:"${out}p1[[:space:]]+freebsd-ufs" gpart show -p "$out"
	atf_check -o file:payload dd if="/dev/${out}p1" bs=512 count=1 status=none
	atf_check -o file:footer tail -c 512 image
}
writable_fixed_vhd_cleanup()
{
	vdisk_cleanup
}

atf_test_case writable_dynamic_vhd cleanup
writable_dynamic_vhd_head()
{
	atf_set descr "Grow a dynamic VHD across two blocks and reopen it"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg diskinfo"
}
writable_dynamic_vhd_body()
{
	local md out size grown capacity

	vdisk_setup
	atf_check "$mkimg" -f vhd -c 16M -o image
	size=$(stat -f %z image)
	atf_check -o save:footer tail -c 512 image
	atf_check dd if=/dev/zero of=zero bs=512 count=2 status=none
	printf 'First VHD block\n' > payload
	atf_check truncate -s 1024 payload
	printf 'Second VHD block\n' | dd of=payload bs=512 seek=1 \
	    conv=notrunc status=none

	md=$(vdisk_md image vhd) || atf_fail "mdconfig failed"
	out="$md.vhd"
	atf_check "$geom" vdisk attach "$md"
	capacity=$(diskinfo "/dev/$out" | awk '{print $3}')
	# mkimg uses 2 MiB blocks.  Cross the boundary at virtual LBA 8192.
	atf_check -o file:zero dd if="/dev/$out" bs=512 skip=8191 \
	    count=2 status=none
	atf_check dd if=payload of="/dev/$out" bs=512 seek=8191 \
	    count=2 status=none
	grown=$(stat -f %z image)
	atf_check_equal "$((size + 2 * (2097152 + 512)))" "$grown"
	printf 'Dynamic VHD backing size: %s -> %s bytes\n' "$size" "$grown"
	atf_check_equal "$capacity" "$(diskinfo "/dev/$out" | awk '{print $3}')"
	atf_check -o file:footer tail -c 512 image
	atf_check -o file:payload dd if="/dev/$out" bs=512 skip=8191 \
	    count=2 status=none
	atf_check dd if=zero of="/dev/$out" bs=512 seek=8190 \
	    count=1 status=none
	atf_check_equal "$grown" "$(stat -f %z image)"
	atf_check "$geom" vdisk detach "$out"
	atf_check mdconfig -d -u "$md"
	atf_check rm md.units

	md=$(vdisk_md image vhd -o readonly) || atf_fail "mdconfig failed"
	out="$md.vhd"
	atf_check "$geom" vdisk attach "$md"
	atf_check -s not-exit:0 -e match:'Read-only file system' \
	    dd if=/dev/zero of="/dev/$out" bs=512 count=1 status=none
	atf_check -o file:payload dd if="/dev/$out" bs=512 skip=8191 \
	    count=2 status=none
	atf_check -o file:zero dd if="/dev/$out" bs=512 skip=8193 \
	    count=2 status=none
	atf_check "$geom" vdisk detach "$out"
	atf_check mdconfig -d -u "$md"
	atf_check rm md.units

	# Simulate an interruption after extending the file but before
	# writing its relocated footer.  Reopen using the leading copy.
	atf_check truncate -s "$((grown + 512))" image
	md=$(vdisk_md image vhd) || atf_fail "mdconfig failed"
	out="$md.vhd"
	atf_check "$geom" vdisk attach "$md"
	atf_check -o file:payload dd if="/dev/$out" bs=512 skip=8191 \
	    count=2 status=none
	atf_check dd if=payload of="/dev/$out" bs=512 seek=12288 \
	    count=2 status=none
	atf_check -o file:footer tail -c 512 image
	atf_check -o file:payload dd if="/dev/$out" bs=512 skip=12288 \
	    count=2 status=none
}
writable_dynamic_vhd_cleanup()
{
	vdisk_cleanup
}

atf_test_case writable_formats cleanup
writable_formats_head()
{
	atf_set descr "Write and reopen standalone QCOW, QCOW2, VHDX and VMDK"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg diskinfo od"
}
writable_formats_body()
{
	local format md out before capacity lba

	vdisk_setup
	printf 'VDISK write beyond the initial data\n' > payload
	atf_check truncate -s 4096 payload
	atf_check dd if=/dev/zero of=zero bs=4096 count=1 status=none
	lba=6144
	for format in qcow qcow2 vhdx vmdk; do
		atf_check "$mkimg" -f "$format" -c 32M -o "write.$format"
		before=$(stat -f %z "write.$format")
		md=$(vdisk_md "write.$format" "$format") ||
		    atf_fail "mdconfig failed"
		out="$md.$format"
		atf_check "$geom" vdisk attach "$md"
		capacity=$(diskinfo "/dev/$out" | awk '{print $3}')
		atf_check -o file:zero dd if="/dev/$out" bs=4096 skip="$lba" \
		    count=1 status=none
		atf_check dd if=payload of="/dev/$out" bs=4096 seek="$lba" \
		    count=1 status=none
		if [ "$format" = vmdk ]; then
			atf_check -o match:'^[[:space:]]*1[[:space:]]*$' \
			    od -An -tu1 -j 72 -N 1 "write.$format"
		fi
		if [ "$format" != vhdx ]; then
			atf_check test "$(stat -f %z "write.$format")" -gt "$before"
		fi
		atf_check_equal "$capacity" \
		    "$(diskinfo "/dev/$out" | awk '{print $3}')"
		atf_check "$geom" vdisk detach "$out"
		if [ "$format" = vmdk ]; then
			atf_check -o match:'^[[:space:]]*0[[:space:]]*$' \
			    od -An -tu1 -j 72 -N 1 "write.$format"
		fi
		atf_check mdconfig -d -u "$md"
		atf_check rm md.units

		md=$(vdisk_md "write.$format" "$format" -o readonly) ||
		    atf_fail "mdconfig failed"
		out="$md.$format"
		atf_check "$geom" vdisk attach "$md"
		atf_check -o file:payload dd if="/dev/$out" bs=4096 skip="$lba" \
		    count=1 status=none
		atf_check -o file:zero dd if="/dev/$out" bs=4096 \
		    skip="$((lba + 1))" count=1 status=none
		atf_check "$geom" vdisk detach "$out"
		atf_check mdconfig -d -u "$md"
		atf_check rm md.units
	done
}
writable_formats_cleanup()
{
	vdisk_cleanup
}

atf_test_case invalid_vhd cleanup
invalid_vhd_head()
{
	atf_set descr "Reject raw disks and VHDs with a bad checksum"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg"
}
invalid_vhd_body()
{
	local md sector

	vdisk_setup
	atf_check "$mkimg" -s gpt -f raw -p freebsd-ufs::2m -o raw
	md=$(vdisk_md raw vhd) || atf_fail "mdconfig failed"
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
	    "$geom" vdisk attach "$md"
	atf_check test ! -c "/dev/${md}.vhd"

	atf_check "$mkimg" -s gpt -f vhdf -p freebsd-ufs::2m -o corrupt
	sector=$((($(stat -f %z corrupt) / 512 - 1) * 512))
	printf '\001' | dd of=corrupt bs=1 seek="$((sector + 511))" \
	    conv=notrunc status=none
	md=$(vdisk_md corrupt vhd) || atf_fail "mdconfig failed"
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
	    "$geom" vdisk attach "$md"
	atf_check test ! -c "/dev/${md}.vhd"
}
invalid_vhd_cleanup()
{
	vdisk_cleanup
}

vdisk_mapped()
{
	local format=$1 suffix=$2 sectorsize=$3
	local md out

	atf_check truncate -s 20m payload
	printf 'VDISK first extent\n' | dd of=payload conv=notrunc status=none
	printf 'VDISK after a hole\n' | dd of=payload bs=1m seek=17 \
	    conv=notrunc status=none
	atf_check "$mkimg" -s gpt -S "$sectorsize" -P "$sectorsize" \
	    -f "$format" -p freebsd-ufs:=payload -o "image.$format"
	md=$(vdisk_md "image.$format" "$suffix") || atf_fail "mdconfig failed"
	out="$md.$suffix"
	atf_check test ! -c "/dev/$out"
	atf_check "$geom" vdisk attach "$md"
	if [ "$format" = vmdks ]; then
		atf_check -s not-exit:0 -e match:'Read-only file system' \
		    dd if=/dev/zero of="/dev/$out" bs="$sectorsize" count=1 \
		    status=none
	fi
	atf_check -o match:"${out}p1[[:space:]]+freebsd-ufs" gpart show -p "$out"
	atf_check_equal "$sectorsize" "$(diskinfo "/dev/$out" | awk '{print $2}')"
	atf_check -o file:payload dd if="/dev/${out}p1" bs=64k status=none
}

atf_test_case mapped_formats cleanup
mapped_formats_head()
{
	atf_set descr "Read mapped and sparse GPT partitions through VDISK"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg gpart diskinfo"
}
mapped_formats_body()
{
	vdisk_setup
	for format in vhd qcow qcow2 vmdk; do
		vdisk_mapped "$format" "$format" 512
	done
	vdisk_mapped vhdx vhdx 4096
}
mapped_formats_cleanup()
{
	vdisk_cleanup
}

atf_test_case stream_vmdk cleanup
stream_vmdk_head()
{
	atf_set descr "Read and inflate grains from an mkimg stream-optimized VMDK"
	atf_set require.user root
	atf_set require.progs "mdconfig mkimg gpart diskinfo"
}
stream_vmdk_body()
{
	vdisk_setup
	if ! "$mkimg" --formats | tr ' ' '\n' | grep -qx vmdks; then
		atf_skip "mkimg does not support vmdks"
	fi
	vdisk_mapped vmdks vmdk 512
}
stream_vmdk_cleanup()
{
	vdisk_cleanup
}

atf_init_test_cases()
{
	atf_add_test_case fixed_vhd
	atf_add_test_case writable_fixed_vhd
	atf_add_test_case writable_dynamic_vhd
	atf_add_test_case writable_formats
	atf_add_test_case invalid_vhd
	atf_add_test_case mapped_formats
	atf_add_test_case stream_vmdk
}
