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

atf_init_test_cases()
{
	atf_add_test_case topology
	atf_add_test_case gpt_backup_restore
	atf_add_test_case gpt_bootcode
	atf_add_test_case gpt_write_policy
	atf_add_test_case gpt_read_only_image
}
