# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

. "$(atf_get_srcdir)/common.sh"

atf_test_case round_trip
round_trip_head()
{
	atf_set descr "Write through two NOP layers and read the data back"
}
round_trip_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -o save:zeros -e ignore dd if=/dev/zero bs=1m count=3
	atf_check -o save:payload tr '\000' B < zeros
	atf_check -e ignore "$ugeom" stream image -w -O 512 disk0 nop nop \
	    < payload
	atf_check -o file:payload -e ignore "$ugeom" stream image -O 512 \
	    -n 3145728 disk0 nop
}

atf_test_case named_io
named_io_head()
{
	atf_set descr "Transfer data between named files and a provider"
}
named_io_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -o save:zeros -e ignore dd if=/dev/zero bs=512 count=2
	atf_check -o save:payload tr '\000' B < zeros
	atf_check -e ignore "$ugeom" stream image -w -i payload -O 512 \
	    disk0 nop < /dev/null
	atf_check -e ignore "$ugeom" stream image -o output -O 512 -n 1024 \
	    disk0 nop
	atf_check cmp payload output
}

atf_test_case named_input_errors
named_input_errors_head()
{
	atf_set descr "Reject missing, short or aliased input files"
}
named_input_errors_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	before=$(sha256 -q image)
	atf_check -s not-exit:0 -e match:'missing:' "$ugeom" stream image -w \
	    -i missing disk0
	printf B > short
	atf_check -s not-exit:0 -e match:'short or unaligned short' \
	    "$ugeom" stream image -w -i short -n 512 disk0
	atf_check ln image alias
	atf_check -s not-exit:0 -e match:'alias:' "$ugeom" stream image -w \
	    -i alias -n 512 disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_test_case pad_final_sector
pad_final_sector_head()
{
	atf_set descr "Zero-fill a partial sector when importing a payload"
}
pad_final_sector_body()
{
	local sectorsize

	ugeom_setup
	printf 'payload' > short
	for sectorsize in 512 4096; do
		make_gpt image "$sectorsize" 64 3
		atf_check -o save:sector -e ignore dd if=/dev/zero \
		    bs="$sectorsize" count=1
		atf_check -o save:sentinel tr '\000' X < sector
		cat sentinel sentinel > prefill
		atf_check -e ignore "$ugeom" stream image -S "$sectorsize" \
		    -w -i prefill -O "$sectorsize" disk0p1
		cat sentinel short > payload
		cp payload expected
		truncate -s "$((2 * sectorsize))" expected
		cat sentinel >> expected

		atf_check -s not-exit:0 -e match:'short or unaligned' \
		    "$ugeom" stream image -S "$sectorsize" -w -i short disk0p1
		atf_check "$ugeom" stream image -S "$sectorsize" -w -z \
		    -i payload disk0p1
		atf_check -o file:expected "$ugeom" stream image \
		    -S "$sectorsize" disk0p1
		atf_check "$ugeom" stream image -S "$sectorsize" -w -z \
		    disk0p1 < /dev/null
		atf_check -o file:expected "$ugeom" stream image \
		    -S "$sectorsize" disk0p1
		atf_check "$ugeom" stream image -S "$sectorsize" -w -z \
		    disk0p1 < payload
		atf_check -o file:expected "$ugeom" stream image \
		    -S "$sectorsize" disk0p1
		rm image
	done
	atf_check truncate -s 512 image
	atf_check truncate -s 513 oversized
	atf_check -s not-exit:0 -e match:'exceeds the size' \
	    "$ugeom" stream image -w -z -i oversized disk0
	atf_check -s not-exit:0 -e match:'-z requires -w' \
	    "$ugeom" stream image -z disk0
	atf_check -s not-exit:0 -e match:'cannot be combined with -n' \
	    "$ugeom" stream image -w -z -n 512 disk0 < /dev/null
}

atf_test_case sparse_output
sparse_output_head()
{
	atf_set descr "Export a raw range as a sparse file of the full length"
}
sparse_output_body()
{
	local before

	ugeom_setup
	atf_check truncate -s 8m image
	printf 'X' | dd of=image bs=1 seek=4096 conv=notrunc status=none
	printf 'Y' | dd of=image bs=1 seek=4194304 conv=notrunc status=none

	atf_check -o save:expected -e ignore dd if=image bs=512 skip=1 \
	    count=10240
	cp expected named
	atf_check "$ugeom" stream image -O 512 -n 5242880 -o named disk0
	atf_check sh -c '"$@" > redirected' sh "$ugeom" stream image \
	    -O 512 -n 5242880 disk0
	atf_check cmp expected named
	atf_check cmp expected redirected
	atf_check truncate -s 5242880 holes
	if [ "$(stat -f %b holes)" -lt "$(stat -f %b expected)" ]; then
		atf_check test "$(stat -f %b named)" -lt \
		    "$(stat -f %b expected)"
		atf_check test "$(stat -f %b redirected)" -lt \
		    "$(stat -f %b expected)"
	fi

	atf_check "$ugeom" stream image -O 5120000 -n 4608 -o named disk0
	atf_check truncate -s 4608 zero
	atf_check cmp zero named
	atf_check sh -c '{ "$@" && printf tail; } > grouped' sh \
	    "$ugeom" stream image -O 5120000 -n 4608 disk0
	cat zero > grouped_expected
	printf tail >> grouped_expected
	atf_check cmp grouped_expected grouped
	atf_check sh -c '"$@" > redirected' sh "$ugeom" stream image -n 0 disk0
	atf_check test ! -s redirected

	before=$(sha256 -q image)
	atf_check ln image alias
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -o alias disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_test_case nonsparse_output
nonsparse_output_head()
{
	atf_set descr "Write every byte to pipes, devices and append streams"
}
nonsparse_output_body()
{
	ugeom_setup
	atf_check truncate -s 8k image
	printf 'X' | dd of=image bs=1 seek=4096 conv=notrunc status=none

	atf_check -o file:image sh -c 'set -o pipefail; "$@" | cat' sh \
	    "$ugeom" stream image disk0
	atf_check "$ugeom" stream image -o /dev/null disk0
	atf_check sh -c '"$@" > /dev/null' sh "$ugeom" stream image disk0

	printf 'prefix' > appended
	cat appended image > expected
	atf_check sh -c '"$@" >> appended' sh "$ugeom" stream image disk0
	atf_check cmp expected appended
	: > appended
	atf_check sh -c '"$@" >> appended' sh "$ugeom" stream image disk0
	atf_check cmp image appended

	# An already-open regular file can contain data beneath its offset.
	cp image existing
	printf 'Y' | dd of=existing bs=1 conv=notrunc status=none
	printf 'Z' | dd of=existing bs=1 seek=4096 conv=notrunc status=none
	atf_check sh -c '"$@" 1<> existing' sh "$ugeom" stream image -n 4096 disk0
	cp image expected
	printf 'Z' | dd of=expected bs=1 seek=4096 conv=notrunc status=none
	atf_check cmp expected existing
}

atf_test_case terminal
terminal_head()
{
	atf_set descr "Reject binary output to a terminal and accept -o"
	atf_set require.progs script
}
terminal_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -s not-exit:0 -o save:tty script -q /dev/null "$ugeom" \
	    stream image -n 512 disk0 < /dev/null
	atf_check -o ignore grep -F \
	    'standard output is a terminal. Use -o output or redirect' tty
	atf_check -o ignore grep -F \
	    'Use a final inspect step for provider information' tty

	atf_check -o ignore script -q /dev/null "$ugeom" stream image \
	    -O 512 -n 1024 -o output disk0 nop < /dev/null
	atf_check -o save:expected -e ignore dd if=image bs=512 skip=1 count=2
	atf_check cmp expected output
}

atf_test_case inspect_json
inspect_json_head()
{
	atf_set descr "Report the final provider through libxo with either option position"
}
inspect_json_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -o save:info -e ignore "$ugeom" stream image disk0 nop \
	    inspect --libxo json,pretty
	atf_check -o ignore grep -E '"name":[[:space:]]*"disk0[.]nop"' info
	atf_check -o ignore grep -E \
	    '"mediasize":[[:space:]]*4194304[,[:space:]]*$' info
	atf_check -o ignore grep -E \
	    '"sectorsize":[[:space:]]*512[,[:space:]]*$' info
	atf_check -o file:info -e ignore "$ugeom" --libxo json,pretty stream \
	    image disk0 nop inspect
}

atf_test_case inspect_arguments
inspect_arguments_head()
{
	atf_set descr "Require inspect to be last and reject transfer options"
}
inspect_arguments_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -s not-exit:0 -e match:'inspect must be the final stream step' \
	    "$ugeom" stream image disk0 inspect nop
	atf_check -s not-exit:0 -e match:'inspect cannot be combined' \
	    "$ugeom" stream image -w disk0 inspect < /dev/null
	for option in -i -o -O -n; do
		atf_check -s not-exit:0 -e match:'inspect cannot be combined' \
		    "$ugeom" stream image "$option" 0 disk0 inspect
	done
	atf_check test ! -e 0
	atf_check -s not-exit:0 -e match:'-i requires -w' \
	    "$ugeom" stream image -i input disk0
	atf_check -o save:sector -e ignore dd if=image bs=512 count=1
	atf_check -o file:sector -e ignore "$ugeom" stream image -n 512 \
	    disk0 nop -Z inspect
}

atf_test_case invalid_io
invalid_io_head()
{
	atf_set descr "Reject short input, misaligned offsets and aliased output"
}
invalid_io_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	before=$(sha256 -q image)
	printf B > short
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -w \
	    -n 512 disk0 nop < short
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -O 1 \
	    -n 512 disk0
	atf_check ln image alias
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -o alias \
	    -n 512 disk0
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_test_case invalid_arguments
invalid_arguments_head()
{
	atf_set descr "Reject obsolete syntax and incompatible stream arguments"
}
invalid_arguments_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -s not-exit:0 -e ignore "$ugeom" geom -f image -t
	atf_check -s not-exit:0 -e ignore "$ugeom" stream -f image disk0
	atf_check -s not-exit:0 -e ignore "$ugeom" -f image -w stream disk0
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -w -o output disk0
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -r disk0
	atf_check -s not-exit:0 -e ignore "$ugeom" geom image -r -t
	atf_check -s not-exit:0 -e match:'illegal option -- w' \
	    "$ugeom" geom image -w -t
	atf_check -s not-exit:0 -e match:'illegal option -- w' \
	    "$ugeom" part image -w show disk0
}

atf_test_case nop_delay
nop_delay_head()
{
	atf_set descr "Block for an injected NOP delay on writes and reads"
}
nop_delay_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -o save:zeros -e ignore dd if=/dev/zero bs=512 count=1
	atf_check -o save:sector tr '\000' B < zeros
	atf_check -e ignore /usr/bin/time -p -o write-time "$ugeom" stream \
	    image -w -n 512 disk0 nop -d 50 -q 100 -x 100 < sector
	atf_check awk '$1 == "real" && $2 >= 0.05 { found = 1 }
	    END { exit !found }' write-time
	atf_check -o file:sector -e ignore /usr/bin/time -p -o read-time \
	    "$ugeom" stream image -n 512 disk0 nop -d 50 -q 100 -x 100
	atf_check awk '$1 == "real" && $2 >= 0.05 { found = 1 }
	    END { exit !found }' read-time
}

atf_test_case nop_options
nop_options_head()
{
	atf_set descr "Apply NOP class options and reject invalid layer options"
}
nop_options_body()
{
	ugeom_setup
	atf_check truncate -s 4m image
	atf_check -o save:zeros -e ignore dd if=/dev/zero bs=512 count=1
	atf_check -o save:sector tr '\000' B < zeros
	atf_check -e ignore dd if=sector of=image bs=512 seek=1 conv=notrunc

	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -n 512 \
	    disk0 nop -d 0
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -n 512 \
	    disk0 nop:50
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -n 512 \
	    disk0 via:UZIP
	atf_check -s not-exit:0 -e ignore "$ugeom" stream image -n 512 \
	    disk0 nop -d 50 -d 60
	atf_check -o file:sector -e ignore "$ugeom" stream image disk0 \
	    nop -o 512 -s 512 -Z named nop
}

atf_test_case temporary_topology
temporary_topology_head()
{
	atf_set descr "Build and inspect a temporary DISK/PART/UZIP/NOP tree"
	atf_set require.progs mkuzip
}
temporary_topology_body()
{
	ugeom_setup
	make_uzip payload compressed
	size=$(stat -f '%z' compressed)
	make_gpt image 512 2048 "$((size / 512))"
	atf_check -o ignore "$ugeom" part image add -b 4096 -s 16 \
	    -t freebsd-ufs disk0
	atf_check "$ugeom" stream image -w -n "$size" disk0p1 < compressed
	atf_check chmod 400 image

	before=$(sha256 -q image)
	atf_check -o file:payload -e ignore "$ugeom" stream image disk0p1 \
	    uzip nop
	printf 'Name: disk0p1.uzip.nop\nMediasize: %s\nSectorsize: 512\n' \
	    "$(stat -f '%z' payload)" > expected
	atf_check -o file:expected -e ignore "$ugeom" stream image disk0p1 \
	    uzip nop inspect
	atf_check -s not-exit:0 -e match:'multiple part children' \
	    "$ugeom" stream image -n 512 disk0 part
	atf_check -o save:range -e ignore dd if=payload bs=512 skip=1 count=2
	atf_check -o file:range -e ignore "$ugeom" stream image -O 512 -n 1024 \
	    disk0 part -p disk0p1 uzip -p disk0p1.uzip nop nop
	atf_check -o save:topology "$ugeom" geom image -t
	atf_check -s exit:1 grep -q '[.]nop' topology
	atf_check_equal "$before" "$(sha256 -q image)"
}

atf_init_test_cases()
{
	atf_add_test_case round_trip
	atf_add_test_case named_io
	atf_add_test_case named_input_errors
	atf_add_test_case pad_final_sector
	atf_add_test_case sparse_output
	atf_add_test_case nonsparse_output
	atf_add_test_case terminal
	atf_add_test_case inspect_json
	atf_add_test_case inspect_arguments
	atf_add_test_case invalid_io
	atf_add_test_case invalid_arguments
	atf_add_test_case nop_delay
	atf_add_test_case nop_options
	atf_add_test_case temporary_topology
}
