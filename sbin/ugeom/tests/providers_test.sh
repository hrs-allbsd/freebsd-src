# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

. "$(atf_get_srcdir)/common.sh"

check_uzip()
{
	ugeom_setup
	make_uzip payload image "$@"
	atf_check -o file:payload "$ugeom" stream image disk0 uzip
}

atf_test_case uzip_zlib
uzip_zlib_head()
{
	atf_set descr "Read a zlib-compressed UZIP provider"
	atf_set require.progs mkuzip
}
uzip_zlib_body()
{
	check_uzip
}

atf_test_case uzip_lzma
uzip_lzma_head()
{
	atf_set descr "Read an LZMA-compressed UZIP provider"
	atf_set require.progs mkuzip
}
uzip_lzma_body()
{
	check_uzip -L
}

atf_test_case uzip_zstd
uzip_zstd_head()
{
	atf_set descr "Read a Zstandard-compressed UZIP provider"
	atf_set require.progs mkuzip
}
uzip_zstd_body()
{
	check_uzip -S
}

atf_test_case ufs_label
ufs_label_head()
{
	atf_set descr "Taste a UFS label from a file-backed provider"
	atf_set require.progs makefs
}
ufs_label_body()
{
	ugeom_setup
	atf_check mkdir tree
	atf_check touch tree/test
	atf_check -o ignore nice -n 20 makefs -t ffs -s 16m \
	    -o version=2,label=ug_label ufs.img tree
	atf_check -o match:'ufs/ug_label' "$ugeom" geom ufs.img -t
}

atf_init_test_cases()
{
	atf_add_test_case uzip_zlib
	atf_add_test_case uzip_lzma
	atf_add_test_case uzip_zstd
	atf_add_test_case ufs_label
}
