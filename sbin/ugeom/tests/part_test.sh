# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

. "$(atf_get_srcdir)/common.sh"

atf_test_case topology
topology_head()
{
	atf_set descr "Read the topology and DISK provider details from an image"
}
topology_body()
{
	ugeom_setup
	atf_check truncate -s 32m image
	atf_check -o match:'^disk0[[:space:]]+DISK[[:space:]]+disk0$' \
	    "$ugeom" geom image -t
	atf_check -o match:'^Geom name: disk0$' "$ugeom" geom image -p disk0
	atf_check -o match:'^Geom name: disk0$' "$ugeom" disk image list
}

atf_test_case gpt_backup_restore
gpt_backup_restore_head()
{
	atf_set descr "Create, list, back up and restore a GPT with 512-byte sectors"
}
gpt_backup_restore_body()
{
	ugeom_setup
	make_gpt image 512 2048 8192
	atf_check -o match:data "$ugeom" part image show -l disk0
	atf_check -o save:table "$ugeom" part image backup disk0
	atf_check truncate -s 32m restore
	atf_check -o ignore "$ugeom" part restore restore -l disk0 < table
	atf_check -o file:table "$ugeom" part restore backup disk0
}

atf_test_case relative_partition_start
relative_partition_start_head()
{
	atf_set descr "Place partitions at aligned offsets from the end of used space"
}
relative_partition_start_body()
{
	local before

	ugeom_setup
	atf_check truncate -s 8m image
	atf_check -o ignore "$ugeom" part image create -s GPT disk0

	# The first usable GPT sector is 40.  Align 40 + 1 upward to 48.
	atf_check -o ignore "$ugeom" part image add -i 7 -b end+1 -a 4k \
	    -s 16 -t freebsd-ufs disk0
	atf_check -o ignore "$ugeom" part image add -i 2 -b +512 \
	    -s 16 -t freebsd-ufs disk0
	atf_check -o ignore "$ugeom" part image add -i 1 -b end+1k -a 4k \
	    -s 16 -t freebsd-ufs disk0

	atf_check -o save:table "$ugeom" part image backup disk0
	awk 'NR > 1 { print $1, $3, $4 }' table > layout
	atf_check -o inline:'1 536 16\n2 512 16\n7 48 16\n' sort layout

	before=$(sha256 -q image)
	atf_check -s not-exit:0 -e match:'Invalid start param' \
	    "$ugeom" part image add -b end+ -s 16 -t freebsd-ufs disk0
	atf_check -s not-exit:0 -e match:'autofill' \
	    "$ugeom" part image add -b end+8m -s 16 -t freebsd-ufs disk0
	atf_check_equal "$before" "$(sha256 -q image)"

	atf_check -o ignore "$ugeom" part image add -i 3 -b end+0 \
	    -t freebsd-ufs disk0
	atf_check -o save:table "$ugeom" part image backup disk0
	atf_check -o inline:'552 15792\n' awk '$1 == 3 {print $3, $4}' table
}

atf_test_case gpt_uuids
gpt_uuids_head()
{
	atf_set descr "Create byte-identical GPT images with explicit GUIDs"
}
gpt_uuids_body()
{
	local before disk_uuid image nil_uuid part_uuid

	ugeom_setup
	disk_uuid=01234567-89ab-4cde-8123-456789abcdef
	part_uuid=abcdef01-2345-4678-9abc-def012345678
	nil_uuid=00000000-0000-0000-0000-000000000000
	for image in one two; do
		atf_check truncate -s 8m "$image"
		atf_check -o ignore "$ugeom" part "$image" create -s GPT \
		    -U "$disk_uuid" disk0
		atf_check -o ignore "$ugeom" part "$image" add -b 64 -s 128 \
		    -t freebsd-ufs -U "$part_uuid" disk0
	done
	atf_check cmp one two
	atf_check -o save:conf "$ugeom" part one list disk0
	atf_check -o match:"diskuuid: $disk_uuid" cat conf
	atf_check -o match:"rawuuid: $part_uuid" cat conf
	atf_check -o match:'disk0[[:space:]]+GPT' "$ugeom" part one show disk0

	before=$(sha256 -q one)
	atf_check -s not-exit:0 -e ignore "$ugeom" part one add -b 192 \
	    -s 128 -t freebsd-ufs -U "$part_uuid" disk0
	atf_check -s not-exit:0 -e ignore "$ugeom" part one add -b 192 \
	    -s 128 -t freebsd-ufs -U "$nil_uuid" disk0
	atf_check_equal "$before" "$(sha256 -q one)"
	atf_check truncate -s 8m invalid
	before=$(sha256 -q invalid)
	atf_check -s not-exit:0 -e ignore "$ugeom" part invalid create \
	    -s GPT -U bogus disk0
	atf_check -s not-exit:0 -e match:'UUID requires GPT' \
	    "$ugeom" part invalid create -s MBR -U "$disk_uuid" disk0
	atf_check_equal "$before" "$(sha256 -q invalid)"
}

atf_test_case gpt_test_uuids
gpt_test_uuids_head()
{
	atf_set descr "Generate reproducible disk and partition GUIDs for GPT tests"
}
gpt_test_uuids_body()
{
	local before disk_uuid image override part_uuid

	ugeom_setup
	disk_uuid=00000000-0000-8000-8000-000000000000
	part_uuid=00000000-0000-8000-8000-000000000001
	override=01234567-89ab-4cde-8123-456789abcdef
	for image in one two; do
		atf_check truncate -s 8m "$image"
		atf_check -o ignore "$ugeom" part "$image" create -s GPT -y disk0
		atf_check -o ignore "$ugeom" part "$image" add -b 64 -s 128 \
		    -t freebsd-ufs -y disk0
		atf_check -o ignore "$ugeom" part "$image" add -b 192 -s 128 \
		    -t freebsd-swap -i 7 -y disk0
		atf_check -o ignore "$ugeom" part "$image" add -b 320 -s 128 \
		    -t freebsd-ufs -i 8 -y -U "$override" disk0
	done
	atf_check cmp one two
	atf_check -o save:guids "$ugeom" part one backup -U disk0
	atf_check -o match:"^# gpart-uuid $disk_uuid$" cat guids
	atf_check -o match:"^# gpart-uuid $part_uuid$" cat guids
	atf_check -o match:'^# gpart-uuid 00000000-0000-8000-8000-000000000007$' \
	    cat guids
	atf_check -o match:"^# gpart-uuid $override$" cat guids

	atf_check truncate -s 8m mixed
	atf_check -o ignore "$ugeom" part mixed create -s GPT -y -U "$override" disk0
	atf_check -o ignore "$ugeom" part mixed add -i 2 -b 64 -s 128 \
	    -t freebsd-ufs -U "$part_uuid" disk0
	atf_check -o save:mixed_guids "$ugeom" part mixed backup -U disk0
	atf_check -o inline:"$override\n" awk 'NR == 1 { print $3 }' mixed_guids
	before=$(sha256 -q mixed)
	atf_check -s not-exit:0 -e ignore "$ugeom" part mixed add \
	    -i 1 -b 192 -s 128 -t freebsd-ufs -y disk0
	atf_check_equal "$before" "$(sha256 -q mixed)"

	atf_check truncate -s 8m mbr
	atf_check -s not-exit:0 -e match:'Test mode requires GPT' \
	    "$ugeom" part mbr create -s MBR -y disk0
	atf_check -o ignore "$ugeom" part mbr create -s MBR disk0
	atf_check -s not-exit:0 -e match:'Test mode requires GPT' \
	    "$ugeom" part mbr add -b 64 -s 128 -t freebsd -y disk0
}

atf_test_case gpt_backup_restore_uuids
gpt_backup_restore_uuids_head()
{
	atf_set descr "Preserve GPT GUIDs only when requested during restore"
}
gpt_backup_restore_uuids_body()
{
	local digest disk_uuid part_uuid second_uuid

	ugeom_setup
	disk_uuid=01234567-89ab-4cde-8123-456789abcdef
	part_uuid=abcdef01-2345-4678-9abc-def012345678
	second_uuid=fedcba98-7654-4321-8123-456789abcdef
	atf_check truncate -s 8m source restored clone
	atf_check -o ignore "$ugeom" part source create -s GPT -U "$disk_uuid" disk0
	atf_check -o ignore "$ugeom" part source add -b 64 -s 128 \
	    -t freebsd-ufs -l data -U "$part_uuid" disk0
	atf_check -o ignore "$ugeom" part source add -b 192 -s 128 \
	    -t freebsd-swap -U "$second_uuid" disk0
	atf_check -o save:extended "$ugeom" part source backup -U disk0
	atf_check -o save:normal "$ugeom" part source backup disk0
	atf_check -o file:normal sed '/^#/d' extended
	atf_check -o ignore "$ugeom" part restored restore -l -U disk0 < extended
	atf_check -o file:extended "$ugeom" part restored backup -U disk0
	atf_check -o ignore "$ugeom" part clone restore -l disk0 < extended
	atf_check -o file:normal "$ugeom" part clone backup disk0
	atf_check -o save:clone_guids "$ugeom" part clone backup -U disk0
	atf_check -o not-match:"$disk_uuid|$part_uuid|$second_uuid" cat clone_guids

	digest=$(sha256 -q restored)
	atf_check -s not-exit:0 -e match:'Incorrect backup format' \
	    "$ugeom" part restored restore -F -U disk0 < normal
	atf_check_equal "$digest" "$(sha256 -q restored)"
	atf_check -o save:missing sed "/^# gpart-uuid $second_uuid/d" extended
	atf_check -s not-exit:0 -e match:'Incorrect backup format' \
	    "$ugeom" part restored restore -F -U disk0 < missing
	atf_check_equal "$digest" "$(sha256 -q restored)"
	atf_check -s not-exit:0 -e match:'requires one target provider' \
	    "$ugeom" part restored restore -U disk0 disk1 < extended
}

atf_test_case gpt_bootcode
gpt_bootcode_head()
{
	atf_set descr "Write partition bootcode through GEOM with 4 KiB sectors"
}
gpt_bootcode_body()
{
	ugeom_setup
	make_gpt image 4096 256 1024
	atf_check -o match:data "$ugeom" part image -S 4096 show -l disk0
	printf 'test through PART BIO\n' > boot
	atf_check -o ignore "$ugeom" part image -S 4096 bootcode -p boot \
	    -i 1 disk0
	atf_check -o save:sector -e ignore dd if=image bs=4096 skip=256 count=1
	atf_check -o file:boot head -c "$(wc -c < boot | tr -d ' ')" sector
}

atf_test_case gpt_physical_sectors
gpt_physical_sectors_head()
{
	atf_set descr "Expose physical sector geometry on DISK and PART providers"
}
gpt_physical_sectors_body()
{
	ugeom_setup
	atf_check truncate -s 32m image
	atf_check -o ignore "$ugeom" part image -P 4096 create -s GPT disk0
	atf_check -o match:'disk0p1 added$' "$ugeom" part image -P 4096 \
	    add -b 40 -s 8 -t freebsd-ufs disk0
	atf_check -o match:'not aligned on 4096 bytes' \
	    "$ugeom" part image -P 4096 add -b 49 -s 8 -t freebsd-ufs disk0
	atf_check -o save:disk "$ugeom" stream image -P 4096 disk0 inspect
	atf_check -o match:'^Sectorsize: 512$' cat disk
	atf_check -o match:'^Stripesize: 4096$' cat disk
	atf_check -o match:'^Stripeoffset: 0$' cat disk
	atf_check -o save:part "$ugeom" stream image -P 4096 disk0p2 inspect
	atf_check -o match:'^Stripesize: 4096$' cat part
	atf_check -o match:'^Stripeoffset: 512$' cat part
	atf_check truncate -s 512 payload
	atf_check -o file:payload "$ugeom" stream image -P 4096 -n 512 disk0p2
	atf_check -o not-match:'Stripesize:' "$ugeom" stream image disk0 inspect
	atf_check -s not-exit:0 -e match:'physical sector size' \
	    "$ugeom" stream image -P 3072 disk0 inspect
	atf_check -s not-exit:0 -e match:'Invalid argument' \
	    "$ugeom" stream image -S 4096 -P 512 disk0 inspect
}

atf_test_case gpt_write_policy
gpt_write_policy_head()
{
	atf_set descr "Reject pending PART changes without writing"
}
gpt_write_policy_body()
{
	ugeom_setup
	make_gpt image 4096 256 1024
	before=$(sha256 -q image)
	atf_check -s not-exit:0 -e match:'requires immediate PART changes' \
	    "$ugeom" part image -S 4096 delete -f x -i 1 disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_test_case gpt_read_only_image
gpt_read_only_image_head()
{
	atf_set descr "List and back up a read-only image and reject changes"
	atf_set require.user unprivileged
}
gpt_read_only_image_body()
{
	ugeom_setup
	make_gpt image 512 2048 8192
	atf_check chmod 400 image
	before=$(sha256 -q image)
	atf_check -o match:data "$ugeom" part image show -l disk0
	atf_check -o match:'^GPT ' "$ugeom" part image backup disk0
	atf_check -o match:'Geom name: disk0' "$ugeom" part image list
	atf_check -o match:'disk0' "$ugeom" part image status
	atf_check -o match:'disk0p1' "$ugeom" geom image -t
	atf_check -s not-exit:0 -e match:'Permission denied' \
	    "$ugeom" part image delete -i 1 disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

make_part_payload()
{
	printf 'payload through GEOM PART\n' > payload
	atf_check truncate -s 2m payload
	atf_check -o save:sector head -c 512 payload
}

atf_test_case apm_round_trip
apm_round_trip_head()
{
	atf_set descr "Create, modify and reopen APM with 512-byte and 4 KiB sectors"
}
apm_round_trip_body()
{
	local sectorsize

	ugeom_setup
	printf 'payload through APM\n' > payload
	for sectorsize in 512 4096; do
		atf_check truncate -s "$sectorsize" payload
		atf_check truncate -s 32m "apm-$sectorsize"
		# A 4 KiB map of this size spans multiple metadata BIOs.
		atf_check -o ignore "$ugeom" part "apm-$sectorsize" \
		    -S "$sectorsize" create -n 300 -s APM disk0
		atf_check -o ignore "$ugeom" part "apm-$sectorsize" \
		    -S "$sectorsize" add -b 512 -i 300 -s 2 \
		    -t freebsd-ufs disk0
		atf_check -o ignore "$ugeom" part "apm-$sectorsize" \
		    -S "$sectorsize" modify -i 300 -l data disk0
		atf_check -o match:'disk0s301[[:space:]]+data' \
		    "$ugeom" part "apm-$sectorsize" -S "$sectorsize" \
		    show -lp disk0
		atf_check "$ugeom" stream "apm-$sectorsize" -S "$sectorsize" \
		    -w -i payload -n "$sectorsize" disk0s301
		atf_check -o file:payload "$ugeom" stream "apm-$sectorsize" \
		    -S "$sectorsize" -n "$sectorsize" disk0s301
	done
}

atf_test_case mkimg_apm
mkimg_apm_head()
{
	atf_set descr "Read a partition from an mkimg APM image"
	atf_set require.progs mkimg
}
mkimg_apm_body()
{
	local sectorsize

	ugeom_setup
	make_part_payload
	for sectorsize in 512 4096; do
		atf_check mkimg -S "$sectorsize" -s apm \
		    -p freebsd-ufs:=payload -o "apm-$sectorsize"
		atf_check -o match:'disk0[[:space:]]+APM' \
		    "$ugeom" part "apm-$sectorsize" -S "$sectorsize" \
		    show -p disk0
		atf_check -o match:'disk0s2[[:space:]]+freebsd-ufs' \
		    "$ugeom" part "apm-$sectorsize" -S "$sectorsize" \
		    show -p disk0
		atf_check -o save:expected head -c "$sectorsize" payload
		atf_check -o file:expected "$ugeom" stream "apm-$sectorsize" \
		    -S "$sectorsize" -n "$sectorsize" disk0s2
	done
}

atf_test_case mkimg_mbr_bsd
mkimg_mbr_bsd_head()
{
	atf_set descr "Read standalone and MBR-nested mkimg BSD disklabels"
	atf_set require.progs mkimg
}
mkimg_mbr_bsd_body()
{
	ugeom_setup
	make_part_payload
	atf_check mkimg -s bsd -p freebsd-ufs:=payload -o bsd
	atf_check -o match:'disk0[[:space:]]+BSD' "$ugeom" part bsd show -p disk0
	atf_check -o file:sector "$ugeom" stream bsd -n 512 disk0a

	atf_check mkimg -s mbr -p freebsd:=bsd -o image
	atf_check -o match:'disk0[[:space:]]+MBR' \
	    "$ugeom" part image show -p disk0
	atf_check -o match:'disk0s1[[:space:]]+BSD' \
	    "$ugeom" part image show -p disk0s1
	atf_check -o file:sector "$ugeom" stream image -n 512 disk0s1a
}

atf_test_case mbr_chs
mbr_chs_head()
{
	atf_set descr "Use the specified CHS geometry in an MBR partition entry"
	atf_set require.progs "$(atf_config_get mkimg_prog mkimg) dd truncate"
}
mbr_chs_body()
{
	local mkimg

	ugeom_setup
	mkimg=$(atf_config_get mkimg_prog mkimg)
	atf_check truncate -s 32m image
	atf_check -s not-exit:0 -e match:'invalid head count' \
	    "$ugeom" part image -H 256 create -s MBR disk0
	atf_check -s not-exit:0 -e match:'invalid sectors per track' \
	    "$ugeom" part image -T 64 create -s MBR disk0
	atf_check -o ignore "$ugeom" part image -H 16 -T 32 create -s MBR disk0
	atf_check -o ignore "$ugeom" part image -H 16 -T 32 \
	    add -t freebsd -b 576 -s 64 disk0
	atf_check "$mkimg" -s mbr -H 16 -T 32 -c 32M \
	    -p freebsd::32k:294912 -o reference
	atf_check -o save:entry dd if=reference bs=1 skip=446 count=16 status=none
	atf_check -o file:entry dd if=image bs=1 skip=446 count=16 status=none
	atf_check -o match:'^Mediasize: 32768$' \
	    "$ugeom" stream image -H 16 -T 32 disk0s1 inspect
}

atf_test_case mkimg_mbr_ebr
mkimg_mbr_ebr_head()
{
	atf_set descr "Read multiple logical partitions from an mkimg EBR chain"
	atf_set require.progs mkimg
}
mkimg_mbr_ebr_body()
{
	ugeom_setup
	make_part_payload
	atf_check mkimg -s ebr -p freebsd::2m -p fat32:=payload -o ebr
	atf_check mkimg -s mbr -p ebr:=ebr -o image
	atf_check -o match:'disk0s1[[:space:]]+EBR' \
	    "$ugeom" part image show -p disk0s1
	atf_check -o match:'disk0s1[+]00000001[[:space:]]+freebsd' \
	    "$ugeom" part image show -p disk0s1
	atf_check -o save:table "$ugeom" part image show -p disk0s1
	provider=$(awk '$4 == "fat32" { print $3 }' table)
	atf_check -o file:sector "$ugeom" stream image -n 512 "$provider"
}

atf_test_case standalone_ebr
standalone_ebr_head()
{
	atf_set descr "Create and reopen a standalone EBR with explicit selection"
}
standalone_ebr_body()
{
	local sectorsize

	ugeom_setup
	for sectorsize in 512 4096; do
		printf 'standalone EBR payload\n' > payload
		atf_check truncate -s "$sectorsize" payload
		atf_check truncate -s 2m image
		atf_check -s not-exit:0 -e ignore "$ugeom" part image \
		    -S "$sectorsize" create -s EBR disk0
		atf_check -o ignore "$ugeom" part image -E -S "$sectorsize" \
		    create -s EBR disk0
		# Leave a forwarding EBR at LBA 0.
		atf_check -o ignore "$ugeom" part image -E -S "$sectorsize" \
		    add -b 4 -s 2 -t freebsd disk0
		atf_check -o ignore "$ugeom" part image -E -S "$sectorsize" \
		    add -b 6 -s 2 -t fat32 disk0
		atf_check -o match:'disk0[+]00000005[[:space:]]+freebsd' \
		    "$ugeom" part image -E -S "$sectorsize" show -p disk0
		atf_check -o match:'disk0[+]00000007[[:space:]]+fat32' \
		    "$ugeom" part image -E -S "$sectorsize" show -p disk0
		atf_check "$ugeom" stream image -E -S "$sectorsize" -w \
		    -i payload disk0+00000007
		atf_check -o file:payload "$ugeom" stream image -E \
		    -S "$sectorsize" disk0+00000007
		atf_check -o ignore "$ugeom" part image -E -S "$sectorsize" \
		    delete -i 5 disk0
		atf_check -o file:payload "$ugeom" stream image -E \
		    -S "$sectorsize" disk0+00000007
		atf_check -o ignore "$ugeom" part image -E -S "$sectorsize" \
		    destroy -F disk0
	done
}

atf_test_case mkimg_standalone_ebr
mkimg_standalone_ebr_head()
{
	atf_set descr "Open standalone EBR images from mkimg without changing MBR tasting"
	atf_set require.progs mkimg
}
mkimg_standalone_ebr_body()
{
	local provider sectorsize

	ugeom_setup
	for sectorsize in 512 4096; do
		printf 'standalone EBR payload\n' > payload
		atf_check truncate -s "$sectorsize" payload
		atf_check mkimg -S "$sectorsize" -s ebr -p freebsd:=payload \
		    -p fat32:=payload -o image
		atf_check -o save:table "$ugeom" part image -E \
		    -S "$sectorsize" show -p disk0
		atf_check -o match:'disk0[[:space:]]+EBR' cat table
		provider=$(awk '$4 == "freebsd" { print $3 }' table)
		atf_check -o file:payload "$ugeom" stream image -E \
		    -S "$sectorsize" "$provider"
		provider=$(awk '$4 == "fat32" { print $3 }' table)
		atf_check -o file:payload "$ugeom" stream image -E \
		    -S "$sectorsize" "$provider"

		atf_check mkimg -S "$sectorsize" -s ebr -p freebsd:=payload \
		    -o single
		atf_check -o match:'disk0[[:space:]]+MBR' \
		    "$ugeom" part single -S "$sectorsize" show -p disk0
		atf_check -o file:payload "$ugeom" stream single -E \
		    -S "$sectorsize" disk0+00000001

		atf_check mkimg -S "$sectorsize" -s gpt -p freebsd-ufs:=payload \
		    -o gpt
		atf_check -o match:'disk0[[:space:]]+GPT' \
		    "$ugeom" part gpt -E -S "$sectorsize" show -p disk0
	done
}

atf_test_case bsd64_round_trip
bsd64_round_trip_head()
{
	atf_set descr "Create and reopen a BSD64 disklabel"
}
bsd64_round_trip_body()
{
	ugeom_setup
	make_part_payload
	atf_check truncate -s 32m image
	atf_check -o ignore "$ugeom" part image create -s BSD64 disk0
	atf_check -o ignore "$ugeom" part image add -s 2m -t freebsd-ufs disk0
	atf_check -o match:'^BSD64 ' "$ugeom" part image backup disk0
	atf_check "$ugeom" stream image -w -i sector -n 512 disk0a
	atf_check -o file:sector "$ugeom" stream image -n 512 disk0a
}

atf_init_test_cases()
{
	atf_add_test_case topology
	atf_add_test_case gpt_backup_restore
	atf_add_test_case relative_partition_start
	atf_add_test_case gpt_uuids
	atf_add_test_case gpt_test_uuids
	atf_add_test_case gpt_backup_restore_uuids
	atf_add_test_case gpt_bootcode
	atf_add_test_case gpt_physical_sectors
	atf_add_test_case gpt_write_policy
	atf_add_test_case gpt_read_only_image
	atf_add_test_case bsd64_round_trip
	atf_add_test_case apm_round_trip
	atf_add_test_case mkimg_apm
	atf_add_test_case mkimg_mbr_bsd
	atf_add_test_case mbr_chs
	atf_add_test_case mkimg_mbr_ebr
	atf_add_test_case standalone_ebr
	atf_add_test_case mkimg_standalone_ebr
}
