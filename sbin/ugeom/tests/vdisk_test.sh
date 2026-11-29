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

atf_init_test_cases()
{
	atf_add_test_case writable_formats
	atf_add_test_case stream_vmdk
}
