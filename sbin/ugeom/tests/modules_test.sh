# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

. "$(atf_get_srcdir)/common.sh"

module_fixture()
{
	libugeom="$UGEOM_MODULE_DIR/libugeom.so.1"
	if [ ! -f "$libugeom" ]; then
		libugeom="$UGEOM_MODULE_DIR/../libugeom.so.1"
	fi
	atf_check test -f "$libugeom"
}

atf_test_case core_only
core_only_head()
{
	atf_set descr "An empty module directory leaves the built-in DISK class"
}
core_only_body()
{
	ugeom_setup
	module_fixture
	atf_check mkdir modules
	atf_check ln -s "$libugeom" modules/geom_legacy.so
	export UGEOM_MODULE_DIR="$PWD/modules"
	atf_check truncate -s 32m image
	atf_check -o match:'^disk0[[:space:]]+DISK[[:space:]]+disk0$' \
	    "$ugeom" geom image -t
	before=$(sha256 -q image)
	atf_check -s not-exit:0 -e match:'Class not found' \
	    "$ugeom" part image create -s GPT disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_test_case part_only
part_only_head()
{
	atf_set descr "The PART module can create and back up a GPT by itself"
}
part_only_body()
{
	ugeom_setup
	atf_check mkdir modules
	atf_check ln -s "$UGEOM_MODULE_DIR/ugeom_part.so" modules/ugeom_part.so
	export UGEOM_MODULE_DIR="$PWD/modules"
	atf_check truncate -s 32m image
	atf_check -o ignore "$ugeom" part image create -s GPT disk0
	atf_check -o match:'^GPT ' "$ugeom" part image backup disk0
}

atf_test_case missing_descriptor
missing_descriptor_head()
{
	atf_set descr "A shared library without a module descriptor is rejected"
}
missing_descriptor_body()
{
	ugeom_setup
	module_fixture
	atf_check mkdir modules
	atf_check ln -s "$libugeom" modules/ugeom_invalid.so
	export UGEOM_MODULE_DIR="$PWD/modules"
	atf_check truncate -s 32m image
	atf_check -s not-exit:0 -e match:'missing ugeom_module descriptor' \
	    "$ugeom" geom image -t
}

atf_test_case duplicate_module
duplicate_module_head()
{
	atf_set descr "Two modules with the same descriptor name are rejected"
}
duplicate_module_body()
{
	ugeom_setup
	atf_check mkdir modules
	atf_check ln -s "$UGEOM_MODULE_DIR/ugeom_part.so" modules/ugeom_part.so
	atf_check ln -s "$UGEOM_MODULE_DIR/ugeom_part.so" modules/ugeom_other.so
	export UGEOM_MODULE_DIR="$PWD/modules"
	atf_check truncate -s 32m image
	atf_check -s not-exit:0 -e match:'duplicate module name' \
	    "$ugeom" geom image -t
}

atf_test_case supported_classes
supported_classes_head()
{
	atf_set descr "All supported engine plugins can be loaded"
}
supported_classes_body()
{
	ugeom_setup
	atf_check truncate -s 32m image
	for class in part concat flashmap label linux_lvm nop shsec union \
	    uzip zero zoned; do
		atf_check test -f "$UGEOM_MODULE_DIR/ugeom_$class.so"
		atf_check -o ignore "$ugeom" "$class" image list
	done
}

atf_test_case unavailable_classes
unavailable_classes_head()
{
	atf_set descr "Excluded engine plugins and serve are unavailable"
}
unavailable_classes_body()
{
	ugeom_setup
	atf_check truncate -s 32m image
	for class in cache ccd mirror mountver multipath raid3 stripe virstor; do
		atf_check test ! -e "$UGEOM_MODULE_DIR/ugeom_$class.so"
		atf_check -s not-exit:0 -e ignore "$ugeom" "$class" image list
	done
	atf_check -s not-exit:0 -e ignore "$ugeom" serve image ./unused
	atf_check test ! -e ./unused
}

atf_init_test_cases()
{
	atf_add_test_case core_only
	atf_add_test_case part_only
	atf_add_test_case missing_descriptor
	atf_add_test_case duplicate_module
	atf_add_test_case supported_classes
	atf_add_test_case unavailable_classes
}
