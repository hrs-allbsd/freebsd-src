# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

. "$(atf_get_srcdir)/common.sh"

atf_test_case writable_formats
writable_formats_head()
{
	atf_set descr "Read, write and reopen VDISK formats as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "$(atf_config_get mkimg_prog mkimg) dd od stat truncate"
}
writable_formats_body()
{
	local before format image mkimg suffix

	ugeom_setup
	mkimg=$(atf_config_get mkimg_prog mkimg)
	printf 'ugeom VDISK writes\n' >payload
	atf_check truncate -s 4096 payload
	atf_check dd if=/dev/zero of=zero bs=4096 count=1 status=none
	for format in vhdf vhd qcow qcow2 vhdx vmdk; do
		image="disk.$format"
		suffix=$format
		if [ "$format" = vhdf ]; then
			suffix=vhd
		fi
		atf_check "$mkimg" -f "$format" -c 32M -o "$image"
		before=$(stat -f %z "$image")
		atf_check -o save:initial "$ugeom" stream "$image" \
		    disk0 vdisk inspect
		atf_check -o match:"Name: disk0\\.$suffix" cat initial
		atf_check -o file:zero "$ugeom" stream "$image" \
		    -O 25165824 -n 4096 disk0 vdisk
		atf_check -e ignore "$ugeom" stream "$image" -w -i payload \
		    -O 25165824 -n 4096 disk0 vdisk nop
		case "$format" in
		vhd|qcow|qcow2|vmdk)
			atf_check test "$(stat -f %z "$image")" -gt "$before"
			;;
		vhdf)
			atf_check_equal "$before" "$(stat -f %z "$image")"
			;;
		esac
		atf_check -o file:initial "$ugeom" stream \
		    "$image" disk0 vdisk inspect
		atf_check -o file:payload "$ugeom" stream "$image" \
		    -O 25165824 -n 4096 disk0 vdisk
		atf_check -o file:zero "$ugeom" stream "$image" \
		    -O 25169920 -n 4096 disk0 vdisk
	done
	atf_check -o match:'^[[:space:]]*0[[:space:]]*$' \
	    od -An -tu1 -j 72 -N 1 disk.vmdk
}

atf_test_case stream_vmdk
stream_vmdk_head()
{
	atf_set descr "Read a partition in a stream-optimized VMDK"
	atf_set require.user unprivileged
	atf_set require.progs "$(atf_config_get mkimg_prog mkimg) cmp truncate"
}
stream_vmdk_body()
{
	local mkimg

	ugeom_setup
	mkimg=$(atf_config_get mkimg_prog mkimg)
	printf 'ugeom VDISK partition\n' >payload
	atf_check truncate -s 4096 payload
	atf_check "$mkimg" -f vmdks -s gpt -p freebsd-ufs:=payload \
	    -c 32M -o stream.vmdk
	atf_check -o file:payload "$ugeom" stream stream.vmdk -n 4096 \
	    disk0 vdisk part -p disk0.vmdkp1
	atf_check cp stream.vmdk original
	atf_check -s not-exit:0 -e match:'Read-only file system' \
	    "$ugeom" stream stream.vmdk -w -i missing -n 4096 disk0 vdisk
	atf_check cmp stream.vmdk original
}

atf_test_case create_vhdf
create_vhdf_head()
{
	atf_set descr "Create a fixed VHD and reopen its GPT as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "cmp dd stat truncate"
}
create_vhdf_body()
{
	ugeom_setup
	atf_check "$ugeom" vdisk disk.vhd create -f vhdf -s 16M
	atf_check_equal 16777728 "$(stat -f %z disk.vhd)"
	atf_check -o match:"Mediasize: 16777216" "$ugeom" stream disk.vhd \
	    disk0 vdisk inspect
	atf_check truncate -s 16M raw
	atf_check -o file:raw "$ugeom" stream disk.vhd disk0 vdisk
	atf_check dd if=disk.vhd of=footer bs=512 skip=32768 status=none
	atf_check -e ignore -s not-exit:0 "$ugeom" vdisk disk.vhd create \
	    -f vhdf -s 16M
	atf_check -e ignore -s not-exit:0 "$ugeom" vdisk invalid.vhd create \
	    -f vhdf -s 513
	atf_check test ! -e invalid.vhd
	atf_check -o file:raw "$ugeom" stream disk.vhd disk0 vdisk
	atf_check -o ignore "$ugeom" part raw create -s gpt disk0
	atf_check -o ignore "$ugeom" part raw add -t freebsd-ufs -s 4M disk0
	atf_check -e ignore "$ugeom" stream disk.vhd -w -i raw disk0 vdisk
	atf_check -e ignore -o match:"Name: disk0.vhdp1" "$ugeom" stream disk.vhd \
	    disk0 vdisk part inspect
	atf_check -o file:footer dd if=disk.vhd bs=512 skip=32768 status=none
}

atf_test_case create_vhd
create_vhd_head()
{
	atf_set descr "Create and grow a dynamic VHD as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "dd stat truncate"
}
create_vhd_body()
{
	local offset

	ugeom_setup
	# This offset uses the first BAT entry in the second BAT sector.
	offset=268435456
	atf_check "$ugeom" vdisk disk.vhd create -f vhd -s 257M
	atf_check_equal 3072 "$(stat -f %z disk.vhd)"
	atf_check truncate -s 512 zero
	printf 'dynamic VHD allocation\n' >payload
	atf_check truncate -s 512 payload
	atf_check -o save:initial "$ugeom" stream disk.vhd disk0 vdisk inspect
	atf_check -o match:"Mediasize: 269484032" cat initial
	atf_check -o file:zero "$ugeom" stream disk.vhd -O "$offset" -n 512 \
	    disk0 vdisk
	atf_check "$ugeom" stream disk.vhd -w -i payload -O "$offset" -n 512 \
	    disk0 vdisk
	atf_check_equal 2100736 "$(stat -f %z disk.vhd)"
	atf_check -o file:initial "$ugeom" stream disk.vhd disk0 vdisk inspect
	atf_check -o file:payload "$ugeom" stream disk.vhd -O "$offset" -n 512 \
	    disk0 vdisk
	atf_check -o file:zero "$ugeom" stream disk.vhd -O "$((offset + 512))" \
	    -n 512 disk0 vdisk
}

atf_test_case vhd_zero_write
vhd_zero_write_head()
{
	atf_set descr "Keep zero writes to unallocated dynamic VHD blocks sparse"
	atf_set require.user unprivileged
}
vhd_zero_write_body()
{
	local boundary allocated

	ugeom_setup
	boundary=$((2 * 1024 * 1024 - 512))
	atf_check "$ugeom" vdisk disk.vhd create -f vhd -s 8M
	cp disk.vhd blank
	atf_check truncate -s 1024 zero
	atf_check "$ugeom" stream disk.vhd -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check cmp blank disk.vhd
	atf_check -o file:zero "$ugeom" stream disk.vhd -O "$boundary" \
	    -n 1024 disk0 vdisk

	# Cross the same boundary with data only in the second block.
	atf_check truncate -s 512 payload
	printf X >> payload
	atf_check truncate -s 1024 payload
	atf_check "$ugeom" stream disk.vhd -w -i payload -O "$boundary" \
	    -n 1024 disk0 vdisk
	allocated=$(stat -f %z disk.vhd)
	atf_check_equal "$(( $(stat -f %z blank) + 2 * 1024 * 1024 + 512 ))" \
	    "$allocated"
	atf_check -o file:payload "$ugeom" stream disk.vhd -O "$boundary" \
	    -n 1024 disk0 vdisk

	# Zeros must still overwrite the previously allocated data.
	atf_check "$ugeom" stream disk.vhd -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check_equal "$allocated" "$(stat -f %z disk.vhd)"
	atf_check -o file:zero "$ugeom" stream disk.vhd -O "$boundary" \
	    -n 1024 disk0 vdisk
}

atf_test_case create_vhd_metadata
create_vhd_metadata_head()
{
	atf_set descr "Create reproducible VHD images with explicit footer metadata"
	atf_set require.user unprivileged
	atf_set require.progs "cmp hexdump tail"
}
create_vhd_metadata_body()
{
	local format id

	ugeom_setup
	id=01234567-89ab-4cde-8123-456789abcdef
	for format in vhdf vhd; do
		atf_check "$ugeom" vdisk "one.$format" create -f "$format" \
		    -s 8M -t 946684801 -U "$id"
		atf_check "$ugeom" vdisk "two.$format" create -f "$format" \
		    -s 8M -t 946684801 -U "$id"
		atf_check cmp "one.$format" "two.$format"
		atf_check -o save:footer tail -c 512 "one.$format"
		atf_check -o inline:00000001 hexdump -v -s 24 -n 4 \
		    -e '1/1 "%02x"' footer
		atf_check -o inline:0123456789ab4cde8123456789abcdef \
		    hexdump -v -s 68 -n 16 -e '1/1 "%02x"' footer
		atf_check -o match:'^Mediasize: 8388608$' "$ugeom" stream \
		    "one.$format" disk0 vdisk inspect
	done
	atf_check -s not-exit:0 -e match:'outside the VHD range' \
	    "$ugeom" vdisk invalid create -f vhdf -s 8M -t 946684799
	atf_check -s not-exit:0 -e match:'outside the VHD range' \
	    "$ugeom" vdisk invalid create -f vhd -s 8M -t 5241652096
	atf_check -s not-exit:0 -e match:'non-zero UUID' "$ugeom" vdisk invalid \
	    create -f vhd -s 8M -U 00000000-0000-0000-0000-000000000000
	atf_check -s not-exit:0 -e match:'require VHD creation' \
	    "$ugeom" vdisk invalid create -f qcow2 -s 8M -U "$id"
	atf_check test ! -e invalid
}

atf_test_case create_vhd_reproducible
create_vhd_reproducible_head()
{
	atf_set descr "Create byte-identical fixed and dynamic VHD images in test mode"
	atf_set require.user unprivileged
}
create_vhd_reproducible_body()
{
	local format id

	ugeom_setup
	id=01234567-89ab-4cde-8123-456789abcdef
	for format in vhdf vhd; do
		atf_check "$ugeom" vdisk "one.$format" create -f "$format" -s 8M -y
		atf_check "$ugeom" vdisk "two.$format" create -f "$format" -s 8M -y
		atf_check cmp "one.$format" "two.$format"
		atf_check -o match:'^Mediasize: 8388608$' "$ugeom" stream \
		    "one.$format" disk0 vdisk inspect
		atf_check -o save:footer tail -c 512 "one.$format"
		atf_check -o inline:01234567 hexdump -v -s 24 -n 4 \
		    -e '1/1 "%02x"' footer
		atf_check -o inline:00000000000040008000000000000001 \
		    hexdump -v -s 68 -n 16 -e '1/1 "%02x"' footer
		if [ "$format" = vhd ]; then
			atf_check -o file:footer dd if=one.vhd bs=512 count=1 status=none
		fi

		atf_check "$ugeom" vdisk "time.$format" create -f "$format" -s 8M \
		    -y -t 946684801
		atf_check -o save:footer tail -c 512 "time.$format"
		atf_check -o inline:00000001 hexdump -v -s 24 -n 4 \
		    -e '1/1 "%02x"' footer
		atf_check -o inline:00000000000040008000000000000001 \
		    hexdump -v -s 68 -n 16 -e '1/1 "%02x"' footer
		atf_check "$ugeom" vdisk "id.$format" create -f "$format" -s 8M -y -U "$id"
		atf_check -o save:footer tail -c 512 "id.$format"
		atf_check -o inline:01234567 hexdump -v -s 24 -n 4 \
		    -e '1/1 "%02x"' footer
		atf_check -o inline:0123456789ab4cde8123456789abcdef \
		    hexdump -v -s 68 -n 16 -e '1/1 "%02x"' footer
	done
}

atf_test_case create_qcow
create_qcow_head()
{
	atf_set descr "Create and grow QCOW and QCOW2 as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "stat truncate"
}
create_qcow_body()
{
	local before format

	ugeom_setup
	atf_check truncate -s 512 zero
	printf 'QCOW allocation\n' >payload
	atf_check truncate -s 512 payload
	for format in qcow qcow2; do
		atf_check "$ugeom" vdisk "$format.img" create -f "$format" \
		    -s 1G
		before=$(stat -f %z "$format.img")
		atf_check -o save:initial "$ugeom" stream "$format.img" \
		    disk0 vdisk inspect
		atf_check -o match:"Mediasize: 1073741824" cat initial
		atf_check -o file:zero "$ugeom" stream "$format.img" \
		    -O 629145600 -n 512 disk0 vdisk
		atf_check "$ugeom" stream "$format.img" -w -i payload \
		    -O 629145600 -n 512 disk0 vdisk
		atf_check test "$(stat -f %z "$format.img")" -gt "$before"
		atf_check -o file:payload "$ugeom" stream "$format.img" \
		    -O 629145600 -n 512 disk0 vdisk
		atf_check -o file:zero "$ugeom" stream "$format.img" \
		    -O 629146112 -n 512 disk0 vdisk
		atf_check -o file:initial "$ugeom" stream "$format.img" \
		    disk0 vdisk inspect
	done
}

atf_test_case qcow_zero_write
qcow_zero_write_head()
{
	atf_set descr "Keep zero writes to unallocated QCOW and QCOW2 clusters sparse"
	atf_set require.user unprivileged
}
qcow_zero_write_body()
{
	local boundary cluster format image

	ugeom_setup
	atf_check truncate -s 1024 zero
	atf_check truncate -s 512 payload
	printf X >> payload
	atf_check truncate -s 1024 payload
	for format in qcow qcow2; do
		case "$format" in
		qcow) cluster=4096 ;;
		qcow2) cluster=65536 ;;
		esac
		image=$format.img
		boundary=$((cluster - 512))
		atf_check "$ugeom" vdisk "$image" create -f "$format" -s 8M
		atf_check cp "$image" blank

		# Neither a data cluster nor its L2 table should be allocated.
		atf_check "$ugeom" stream "$image" -w -i zero -O "$boundary" \
		    -n 1024 disk0 vdisk
		atf_check cmp blank "$image"

		# Only the second cluster contains nonzero input.
		atf_check "$ugeom" stream "$image" -w -i payload -O "$boundary" \
		    -n 1024 disk0 vdisk
		atf_check_equal "$(( $(stat -f %z blank) + 2 * cluster ))" \
		    "$(stat -f %z "$image")"
		atf_check -o file:payload "$ugeom" stream "$image" -O "$boundary" \
		    -n 1024 disk0 vdisk

		# The first data cluster remains absent in an allocated L2 table.
		atf_check cp "$image" reference
		atf_check "$ugeom" stream "$image" -w -i zero -O "$boundary" \
		    -n 512 disk0 vdisk
		atf_check cmp reference "$image"

		atf_check "$ugeom" stream "$image" -w -i zero -O "$boundary" \
		    -n 1024 disk0 vdisk
		atf_check_equal "$(stat -f %z reference)" "$(stat -f %z "$image")"
		atf_check -o file:zero "$ugeom" stream "$image" -O "$boundary" \
		    -n 1024 disk0 vdisk
	done
}

atf_test_case qcow_4kn
qcow_4kn_head()
{
	atf_set descr "Attach QCOW and QCOW2 with 4 KiB logical sectors"
	atf_set require.user unprivileged
	atf_set require.progs "$(atf_config_get mkimg_prog mkimg) truncate"
}
qcow_4kn_body()
{
	local format mkimg

	ugeom_setup
	mkimg=$(atf_config_get mkimg_prog mkimg)
	printf 'QCOW 4 KiB sector payload\n' > payload
	atf_check truncate -s 4096 payload
	for format in qcow qcow2; do
		atf_check "$mkimg" -f "$format" -S 4096 -s gpt \
		    -p freebsd-ufs:=payload -c 32M -o "$format.img"
		atf_check -o match:'^Sectorsize: 512$' "$ugeom" stream \
		    "$format.img" disk0 vdisk inspect
		atf_check -o match:'^Sectorsize: 4096$' "$ugeom" stream \
		    "$format.img" disk0 vdisk -S 4096 inspect
		atf_check -o file:payload "$ugeom" stream "$format.img" \
		    -n 4096 disk0 vdisk -S 4096 -p "disk0.$format" part
		atf_check "$ugeom" stream "$format.img" -w -i payload \
		    -O 25165824 -n 4096 disk0 vdisk -S 4096
		atf_check -o file:payload "$ugeom" stream "$format.img" \
		    -O 25165824 -n 4096 disk0 vdisk -S 4096
		atf_check -s not-exit:0 -e match:'must be sector-aligned' \
		    "$ugeom" stream "$format.img" -O 512 -n 4096 \
		    disk0 vdisk -S 4096
		atf_check "$ugeom" vdisk partial create -f "$format" -s 8704
		atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
		    "$ugeom" stream partial disk0 vdisk -S 4096 inspect
		atf_check rm partial
	done
	atf_check "$ugeom" vdisk disk.vhd create -f vhdf -s 8M
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
	    "$ugeom" stream disk.vhd disk0 vdisk -S 4096 inspect
}

atf_test_case create_vhdx
create_vhdx_head()
{
	atf_set descr "Create and grow VHDX as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "stat truncate"
}
create_vhdx_body()
{

	ugeom_setup
	atf_check "$ugeom" vdisk disk.vhdx create -f vhdx -s 64M
	atf_check_equal 4194304 "$(stat -f %z disk.vhdx)"
	atf_check truncate -s 512 zero
	printf 'VHDX allocation\n' >payload
	atf_check truncate -s 512 payload
	atf_check -o save:initial "$ugeom" stream disk.vhdx disk0 vdisk inspect
	atf_check -o match:"Mediasize: 67108864" cat initial
	atf_check -o file:zero "$ugeom" stream disk.vhdx -O 50331648 -n 512 \
	    disk0 vdisk
	atf_check "$ugeom" stream disk.vhdx -w -i payload -O 50331648 -n 512 \
	    disk0 vdisk
	atf_check_equal 22020096 "$(stat -f %z disk.vhdx)"
	atf_check -o file:payload "$ugeom" stream disk.vhdx -O 50331648 -n 512 \
	    disk0 vdisk
	atf_check -o file:zero "$ugeom" stream disk.vhdx -O 50332160 -n 512 \
	    disk0 vdisk
	atf_check -o file:initial "$ugeom" stream disk.vhdx disk0 vdisk inspect
}

atf_test_case create_vhdx_sectors
create_vhdx_sectors_head()
{
	atf_set descr "Create VHDX with the requested virtual sector sizes"
	atf_set require.user unprivileged
}
create_vhdx_sectors_body()
{
	local logical physical

	ugeom_setup
	printf 'VHDX virtual sectors\n' > payload
	atf_check truncate -s 4096 payload
	for logical in 512 4096; do
		physical=4096
		# For 4Kn, exercise the physical-size default.
		set --
		if [ "$logical" -eq 512 ]; then
			set -- -P "$physical"
		fi
		atf_check "$ugeom" vdisk disk.vhdx create -f vhdx -s 8M \
		    -S "$logical" "$@"
		atf_check -o save:geometry "$ugeom" stream disk.vhdx disk0 \
		    vdisk inspect
		atf_check -o match:"^Sectorsize: $logical$" cat geometry
		atf_check -o match:"^Stripesize: $physical$" cat geometry
		atf_check "$ugeom" stream disk.vhdx -w -i payload -O 4096 \
		    -n 4096 disk0 vdisk
		atf_check -o file:payload "$ugeom" stream disk.vhdx -O 4096 \
		    -n 4096 disk0 vdisk
		atf_check rm disk.vhdx
	done
	atf_check -s not-exit:0 -e match:'physical at least logical' \
	    "$ugeom" vdisk invalid create -f vhdx -s 8M -S 4096 -P 512
	atf_check -s not-exit:0 -e match:'512 or 4096' \
	    "$ugeom" vdisk invalid create -f vhdx -s 8M -S 1024
	atf_check -s not-exit:0 -e match:'multiple of the logical sector size' \
	    "$ugeom" vdisk invalid create -f vhdx -s 8389120 -S 4096
	atf_check -s not-exit:0 -e match:'require VHDX creation' \
	    "$ugeom" vdisk invalid create -f vhd -s 8M -P 4096
	atf_check test ! -e invalid
}

atf_test_case create_vhdx_reproducible
create_vhdx_reproducible_head()
{
	atf_set descr "Create byte-identical empty VHDX images in test mode"
	atf_set require.user unprivileged
}
create_vhdx_reproducible_body()
{
	local logical

	ugeom_setup
	for logical in 512 4096; do
		atf_check "$ugeom" vdisk one.vhdx create -f vhdx -s 8M \
		    -S "$logical" -P 4096 -y
		atf_check "$ugeom" vdisk two.vhdx create -f vhdx -s 8M \
		    -S "$logical" -P 4096 -y
		atf_check cmp one.vhdx two.vhdx
		atf_check -o match:"^Sectorsize: $logical$" "$ugeom" stream \
		    one.vhdx disk0 vdisk inspect
		atf_check rm one.vhdx two.vhdx
	done
	atf_check "$ugeom" vdisk one.vhdx create -f vhdx -s 8M -y
	atf_check "$ugeom" vdisk two.vhdx create -f vhdx -s 8M
	atf_check -s exit:1 -o ignore cmp one.vhdx two.vhdx
	atf_check -s not-exit:0 -e match:'test mode requires VHD, VHDX, or VMDK creation' \
	    "$ugeom" vdisk invalid create -f qcow2 -s 8M -y
	atf_check test ! -e invalid
}

atf_test_case write_vhdx_reproducible
write_vhdx_reproducible_head()
{
	atf_set descr "Populate byte-identical VHDX images in test mode"
	atf_set require.user unprivileged
}
write_vhdx_reproducible_body()
{
	local image boundary

	ugeom_setup
	boundary=$((16 * 1024 * 1024 - 512))
	atf_check truncate -s 512 zero
	printf X > payload
	atf_check truncate -s 512 payload
	printf Y >> payload
	atf_check truncate -s 1024 payload
	printf Z > overwrite
	atf_check truncate -s 512 overwrite
	for image in one.vhdx two.vhdx; do
		atf_check "$ugeom" vdisk "$image" create -f vhdx -s 48M -y
		atf_check cp "$image" blank
		atf_check "$ugeom" stream "$image" -w -i zero -n 512 \
		    disk0 vdisk -y
		atf_check cmp blank "$image"

		# Allocate two blocks in one attachment, using the log twice.
		atf_check "$ugeom" stream "$image" -w -i payload \
		    -O "$boundary" -n 1024 disk0 vdisk -y
		atf_check -o file:payload "$ugeom" stream "$image" \
		    -O "$boundary" -n 1024 disk0 vdisk
		# Overwrite allocated data after reattach, without a BAT update.
		atf_check "$ugeom" stream "$image" -w -i overwrite \
		    -O "$boundary" -n 512 disk0 vdisk -y
		atf_check -o file:overwrite "$ugeom" stream "$image" \
		    -O "$boundary" -n 512 disk0 vdisk
		# Reattach and allocate one more block.
		atf_check "$ugeom" stream "$image" -w -i payload -O 33554432 \
		    -n 1024 disk0 vdisk -y
		atf_check -o file:payload "$ugeom" stream "$image" \
		    -O 33554432 -n 1024 disk0 vdisk
	done
	atf_check cmp one.vhdx two.vhdx
}

atf_test_case vhdx_zero_write
vhdx_zero_write_head()
{
	atf_set descr "Keep zero writes to unallocated VHDX blocks sparse"
	atf_set require.user unprivileged
}
vhdx_zero_write_body()
{
	local boundary

	ugeom_setup
	boundary=$((16 * 1024 * 1024 - 512))
	atf_check "$ugeom" vdisk disk.vhdx create -f vhdx -s 64M
	atf_check cp disk.vhdx blank
	atf_check truncate -s 1024 zero
	atf_check "$ugeom" stream disk.vhdx -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check cmp blank disk.vhdx
	atf_check -o file:zero "$ugeom" stream disk.vhdx -O "$boundary" \
	    -n 1024 disk0 vdisk

	# Allocate only the second block and the staging area for its BAT write.
	atf_check truncate -s 512 payload
	printf X >> payload
	atf_check truncate -s 1024 payload
	atf_check "$ugeom" stream disk.vhdx -w -i payload -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check_equal 22020096 "$(stat -f %z disk.vhdx)"
	atf_check -o file:payload "$ugeom" stream disk.vhdx -O "$boundary" \
	    -n 1024 disk0 vdisk

	# The first block is still unallocated after the logged BAT update.
	atf_check cp disk.vhdx allocated
	atf_check "$ugeom" stream disk.vhdx -w -i zero -O "$boundary" \
	    -n 512 disk0 vdisk
	atf_check cmp allocated disk.vhdx

	atf_check "$ugeom" stream disk.vhdx -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check_equal 22020096 "$(stat -f %z disk.vhdx)"
	atf_check -o file:zero "$ugeom" stream disk.vhdx -O "$boundary" \
	    -n 1024 disk0 vdisk
}

atf_test_case vhdx_sector_geometry
vhdx_sector_geometry_head()
{
	atf_set descr "Expose the logical and physical sector sizes of VHDX"
	atf_set require.user unprivileged
	atf_set require.progs "$(atf_config_get mkimg_prog mkimg) truncate"
}
vhdx_sector_geometry_body()
{
	local logical mkimg physical

	ugeom_setup
	mkimg=$(atf_config_get mkimg_prog mkimg)
	printf 'VHDX sector geometry\n' > payload
	atf_check truncate -s 4096 payload
	for logical in 512 4096; do
		for physical in 512 4096; do
			[ "$physical" -ge "$logical" ] || continue
			atf_check "$mkimg" -f vhdx -S "$logical" -P "$physical" \
			    -s gpt -p freebsd-ufs:=payload -c 8M -o disk.vhdx
			atf_check -e ignore -o save:geometry "$ugeom" stream disk.vhdx \
			    disk0 vdisk inspect
			atf_check -o match:"^Sectorsize: $logical$" cat geometry
			atf_check -o match:"^Stripesize: $physical$" cat geometry
			atf_check -o match:'^Stripeoffset: 0$' cat geometry
			atf_check -e ignore -o file:payload "$ugeom" stream disk.vhdx \
			    -n 4096 disk0 vdisk part -p disk0.vhdxp1
		done
	done
	atf_check -e ignore -o match:'"stripesize":[[:space:]]*4096' \
	    "$ugeom" stream disk.vhdx disk0 vdisk inspect --libxo json
	atf_check "$mkimg" -f vhdx -P 8192 -c 8M -o invalid.vhdx
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image.*error 22' \
	    "$ugeom" stream invalid.vhdx disk0 vdisk inspect
}

atf_test_case create_vmdk
create_vmdk_head()
{
	atf_set descr "Create and grow a sparse VMDK as an ordinary user"
	atf_set require.user unprivileged
	atf_set require.progs "od stat truncate"
}
create_vmdk_body()
{

	ugeom_setup
	atf_check "$ugeom" vdisk disk.vmdk create -f vmdk -s 67109376
	atf_check_equal 65536 "$(stat -f %z disk.vmdk)"
	atf_check truncate -s 512 zero
	printf 'VMDK allocation\n' >payload
	atf_check truncate -s 512 payload
	atf_check -o save:initial "$ugeom" stream disk.vmdk disk0 vdisk inspect
	atf_check -o match:"Mediasize: 67109376" cat initial
	atf_check -o file:zero "$ugeom" stream disk.vmdk -O 67108864 -n 512 \
	    disk0 vdisk
	atf_check "$ugeom" stream disk.vmdk -w -i payload -O 67108864 -n 512 \
	    disk0 vdisk
	atf_check_equal 131072 "$(stat -f %z disk.vmdk)"
	atf_check -o file:payload "$ugeom" stream disk.vmdk -O 67108864 -n 512 \
	    disk0 vdisk
	atf_check -o file:zero "$ugeom" stream disk.vmdk -O 67108352 -n 512 \
	    disk0 vdisk
	atf_check -o file:initial "$ugeom" stream disk.vmdk disk0 vdisk inspect
	atf_check -o match:'^[[:space:]]*0[[:space:]]*$' \
	    od -An -tu1 -j 72 -N 1 disk.vmdk
}

atf_test_case create_vmdk_reproducible
create_vmdk_reproducible_head()
{
	atf_set descr "Create and populate byte-identical sparse VMDK test images"
	atf_set require.user unprivileged
}
create_vmdk_reproducible_body()
{
	local image

	ugeom_setup
	atf_check "$ugeom" vdisk one.vmdk create -f vmdk -s 8M -H 8 -T 32 -y
	atf_check "$ugeom" vdisk two.vmdk create -f vmdk -s 8M -H 8 -T 32 -y
	atf_check cmp one.vmdk two.vmdk
	atf_check -o save:desc dd if=one.vmdk bs=512 skip=1 count=1 status=none
	atf_check -o ignore grep -aFx 'CID=00000000' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.heads = "8"' desc
	atf_check -o match:'^Mediasize: 8388608$' "$ugeom" stream one.vmdk \
	    disk0 vdisk inspect

	atf_check truncate -s 512 zero
	atf_check "$ugeom" stream one.vmdk -w -i zero -n 512 disk0 vdisk -y
	atf_check cmp one.vmdk two.vmdk
	printf X > payload
	atf_check truncate -s 512 payload
	for image in one.vmdk two.vmdk; do
		atf_check "$ugeom" stream "$image" -w -i payload -n 512 \
		    disk0 vdisk -y
		atf_check "$ugeom" stream "$image" -w -i payload -O 65536 \
		    -n 512 disk0 vdisk -y
		atf_check -o file:payload "$ugeom" stream "$image" -n 512 \
		    disk0 vdisk
		atf_check -o file:payload "$ugeom" stream "$image" -O 65536 \
		    -n 512 disk0 vdisk
	done
	atf_check cmp one.vmdk two.vmdk
	atf_check -o save:desc dd if=one.vmdk bs=512 skip=1 count=1 status=none
	atf_check -o ignore grep -aFx 'CID=00000002' desc
	atf_check -o match:'^[[:space:]]*0[[:space:]]*$' \
	    od -An -tu1 -j 72 -N 1 one.vmdk
	atf_check -s not-exit:0 -e match:'vdisk -y requires stream -w' \
	    "$ugeom" stream one.vmdk -n 512 disk0 vdisk -y
	atf_check "$ugeom" vdisk other.vhd create -f vhd -s 8M
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
	    "$ugeom" stream other.vhd -w -i payload -n 512 disk0 vdisk -y
}

atf_test_case vmdk_zero_write
vmdk_zero_write_head()
{
	atf_set descr "Keep zero writes to unallocated VMDK grains sparse"
	atf_set require.user unprivileged
}
vmdk_zero_write_body()
{
	local boundary

	ugeom_setup
	boundary=$((32 * 1024 * 1024 - 512))
	atf_check "$ugeom" vdisk disk.vmdk create -f vmdk -s 64M
	atf_check cp disk.vmdk blank
	atf_check truncate -s 1024 zero
	atf_check "$ugeom" stream disk.vmdk -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check cmp blank disk.vmdk
	atf_check -o file:zero "$ugeom" stream disk.vmdk -O "$boundary" \
	    -n 1024 disk0 vdisk

	# The two grains are in different grain tables.
	atf_check truncate -s 512 payload
	printf X >> payload
	atf_check truncate -s 1024 payload
	atf_check "$ugeom" stream disk.vmdk -w -i payload -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check_equal 131072 "$(stat -f %z disk.vmdk)"
	atf_check -o file:payload "$ugeom" stream disk.vmdk -O "$boundary" \
	    -n 1024 disk0 vdisk

	atf_check cp disk.vmdk allocated
	atf_check "$ugeom" stream disk.vmdk -w -i zero -O "$boundary" \
	    -n 512 disk0 vdisk
	atf_check cmp allocated disk.vmdk

	atf_check "$ugeom" stream disk.vmdk -w -i zero -O "$boundary" \
	    -n 1024 disk0 vdisk
	atf_check_equal 131072 "$(stat -f %z disk.vmdk)"
	atf_check -o file:zero "$ugeom" stream disk.vmdk -O "$boundary" \
	    -n 1024 disk0 vdisk
}

atf_test_case create_container_chs
create_container_chs_head()
{
	atf_set descr "Store creation geometry in VHD and VMDK containers"
	atf_set require.user unprivileged
}
create_container_chs_body()
{
	local format

	ugeom_setup
	for format in vhdf vhd vmdk; do
		atf_check "$ugeom" vdisk "disk.$format" create -f "$format" \
		    -s 8M -H 8 -T 32
		atf_check -o match:'^Mediasize: 8388608$' "$ugeom" stream \
		    "disk.$format" disk0 vdisk inspect
	done
	for format in vhdf vhd; do
		atf_check -o save:footer tail -c 512 "disk.$format"
		atf_check -o inline:00400820 hexdump -v -s 56 -n 4 \
		    -e '1/1 "%02x"' footer
	done
	atf_check -o file:footer dd if=disk.vhd bs=512 count=1 status=none
	atf_check -o save:desc dd if=disk.vmdk bs=512 skip=1 count=1 status=none
	atf_check -o ignore grep -aFx 'ddb.geometry.cylinders = "64"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.heads = "8"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.sectors = "32"' desc

	atf_check "$ugeom" vdisk partial.vhd create -f vhd -s 8M -H 8
	atf_check -o inline:00780811 hexdump -v -s 56 -n 4 \
	    -e '1/1 "%02x"' partial.vhd
	atf_check -s not-exit:0 -e match:'CHS options require VHD or VMDK' \
	    "$ugeom" vdisk invalid create -f vhdx -s 8M -H 8
	atf_check -s not-exit:0 -e match:'invalid sectors per track' \
	    "$ugeom" vdisk invalid create -f vmdk -s 8M -T 64
	atf_check -s not-exit:0 -e match:'invalid head count' \
	    "$ugeom" vdisk invalid create -f vhd -s 8M -H 256
	atf_check test ! -e invalid
}

atf_test_case export_vmdks
export_vmdks_head()
{
	atf_set descr "Export a provider to stream-optimized VMDK"
	atf_set require.user unprivileged
	atf_set require.progs "cat cmp dd sh truncate"
}
export_vmdks_body()
{

	ugeom_setup
	atf_check truncate -s 131584 image
	printf 'exported partial grain\n' >tail
	atf_check dd if=tail of=image bs=512 seek=256 conv=notrunc status=none
	atf_check "$ugeom" stream image -f vmdks -o named.vmdk disk0
	atf_check -o save:piped.vmdk sh -c \
	    '"$1" stream image -f vmdks disk0 | cat' sh "$ugeom"
	atf_check cmp named.vmdk piped.vmdk
	atf_check -o file:image "$ugeom" stream named.vmdk disk0 vdisk
	atf_check -o match:"Mediasize: 131584" "$ugeom" stream named.vmdk \
	    disk0 vdisk inspect
	atf_check -s not-exit:0 -e match:"cannot be combined" \
	    "$ugeom" stream image -f vmdks -w disk0
	atf_check -s not-exit:0 -e match:"cannot be combined" \
	    "$ugeom" stream image -f vmdks disk0 inspect
}

atf_test_case export_vmdks_chs
export_vmdks_chs_head()
{
	atf_set descr "Store the CHS geometry of the selected VMDK export range"
	atf_set require.user unprivileged
}
export_vmdks_chs_body()
{
	ugeom_setup
	atf_check truncate -s 8M image
	printf 'exported range\n' > payload
	atf_check dd if=payload of=image bs=512 seek=1 conv=notrunc status=none
	atf_check -o save:expected dd if=image bs=512 skip=1 count=8192 status=none
	atf_check "$ugeom" stream image -f vmdks -H 8 -T 32 -O 512 \
	    -n 4194304 -o disk.vmdk disk0
	atf_check -o save:desc dd if=disk.vmdk bs=512 skip=1 count=1 status=none
	atf_check -o ignore grep -aFx 'ddb.geometry.cylinders = "32"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.heads = "8"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.sectors = "32"' desc
	atf_check -o file:expected "$ugeom" stream disk.vmdk disk0 vdisk

	atf_check -o save:partial.vmdk "$ugeom" stream image -f vmdks \
	    -T 32 -O 512 -n 4194304 disk0
	atf_check -o save:desc dd if=partial.vmdk bs=512 skip=1 count=1 status=none
	atf_check -o ignore grep -aFx 'ddb.geometry.cylinders = "16"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.heads = "16"' desc
	atf_check -o ignore grep -aFx 'ddb.geometry.sectors = "32"' desc
}

atf_init_test_cases()
{
	atf_add_test_case writable_formats
	atf_add_test_case stream_vmdk
	atf_add_test_case create_vhdf
	atf_add_test_case create_vhd
	atf_add_test_case vhd_zero_write
	atf_add_test_case create_vhd_metadata
	atf_add_test_case create_vhd_reproducible
	atf_add_test_case create_qcow
	atf_add_test_case qcow_zero_write
	atf_add_test_case qcow_4kn
	atf_add_test_case create_vhdx
	atf_add_test_case create_vhdx_sectors
	atf_add_test_case create_vhdx_reproducible
	atf_add_test_case write_vhdx_reproducible
	atf_add_test_case vhdx_zero_write
	atf_add_test_case vhdx_sector_geometry
	atf_add_test_case create_vmdk
	atf_add_test_case create_vmdk_reproducible
	atf_add_test_case vmdk_zero_write
	atf_add_test_case create_container_chs
	atf_add_test_case export_vmdks
	atf_add_test_case export_vmdks_chs
}
