# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

ugeom_setup()
{
	ugeom=$(atf_config_get ugeom_prog /sbin/ugeom)
	UGEOM_MODULE_DIR=$(atf_config_get ugeom_module_dir /lib/ugeom)
	export UGEOM_MODULE_DIR
	atf_check test -x "$ugeom"
	atf_check test -d "$UGEOM_MODULE_DIR"
}

make_gpt()
{
	local image=$1 sectorsize=$2 start=$3 size=$4

	atf_check truncate -s 32m "$image"
	atf_check -o ignore "$ugeom" part "$image" -S "$sectorsize" \
	    create -s GPT disk0
	atf_check -o ignore "$ugeom" part "$image" -S "$sectorsize" \
	    add -b "$start" -s "$size" -t freebsd-ufs -l data disk0
}

make_uzip()
{
	local payload=$1 image=$2
	shift 2

	atf_check -o save:zeros -e ignore dd if=/dev/zero bs=64k count=2
	atf_check -o "save:$payload" tr '\000' A < zeros
	atf_check -o ignore -e ignore mkuzip "$@" -o "$image" "$payload"
}
