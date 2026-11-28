# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

vdisk_setup()
{
	geom=$(atf_config_get vdisk_geom /sbin/geom)
}

vdisk_md()
{
	local md

	md=$(mdconfig -a -t vnode -f "$PWD/$1") ||
	    atf_fail "Could not attach the test image"
	echo "$md $2" >> md.units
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

atf_test_case unsupported_image cleanup
unsupported_image_head()
{
	atf_set descr "An image provider requires a VDISK format backend"
	atf_set require.user root
	atf_set require.progs "mdconfig"
}
unsupported_image_body()
{
	local md

	vdisk_setup
	atf_check truncate -s 2m image
	md=$(vdisk_md image vdisk) || atf_fail "mdconfig failed"
	atf_check -s not-exit:0 -e match:'Cannot attach virtual disk image' \
	    "$geom" vdisk attach "$md"
	atf_check test ! -c "/dev/${md}.vdisk"
}
unsupported_image_cleanup()
{
	vdisk_cleanup
}

atf_init_test_cases()
{
	atf_add_test_case unsupported_image
}
