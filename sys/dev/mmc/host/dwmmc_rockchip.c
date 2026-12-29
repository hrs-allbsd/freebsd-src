/*
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 * Copyright 2017 Emmanuel Vadot <manu@freebsd.org>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 * ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/param.h>
#include <sys/kernel.h>
#include <sys/bus.h>
#include <sys/module.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/queue.h>
#include <sys/taskqueue.h>
#include <sys/sysctl.h>

#include <machine/bus.h>

#include <dev/mmc/bridge.h>
#include <dev/mmc/mmc_fdt_helpers.h>

#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/clk.h>

#include <sys/gpio.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/syscon/syscon.h>
#include "syscon_if.h"
#include <dev/mmc/host/dwmmc_var.h>
#include <dev/mmc/host/dwmmc_reg.h>
#include <dev/mmc/host/dwmmc_clock.h>

#include "opt_mmccam.h"

enum RKTYPE {
	RK2928 = 1,
	RK3288,
	RK3528,
};

static struct ofw_compat_data compat_data[] = {
	{"rockchip,rk3528-dw-mshc",	RK3528},
	{"rockchip,rk2928-dw-mshc",	RK2928},
	{"rockchip,rk3288-dw-mshc",	RK3288},
	{NULL,				0},
};

static int dwmmc_rockchip_update_ios(struct dwmmc_softc *sc, struct mmc_ios *ios);

static int
rk3528_sd_clock_snapshot(SYSCTL_HANDLER_ARGS)
{
	struct dwmmc_softc *sc = arg1;
	uint64_t ciu;
	uint32_t div, src, ena, width, uhs, requested;
	char text[384];
	int error;

	if (sc->ciu == NULL)
		return (ENOENT);
	error = clk_get_freq(sc->ciu, &ciu);
	if (error != 0)
		return (error);
	mtx_lock(&sc->sc_mtx);
	div = bus_read_4(sc->res[0], SDMMC_CLKDIV);
	src = bus_read_4(sc->res[0], SDMMC_CLKSRC);
	ena = bus_read_4(sc->res[0], SDMMC_CLKENA);
	width = bus_read_4(sc->res[0], SDMMC_CTYPE);
	uhs = bus_read_4(sc->res[0], SDMMC_UHS_REG);
	requested = sc->host.ios.clock;
	mtx_unlock(&sc->sc_mtx);
	/*
	 * RK3528 CLKGEN divides CIU by two before the DW-MSHC divider.
	 * This is a best-effort snapshot, not a measurement at the pins.
	 */
	snprintf(text, sizeof(text), "requested_hz=%u ciu_hz=%ju "
	    "input_hz=%ju clkdiv=%#x clksrc=%#x clkena=%#x ctype=%#x "
	    "uhs=%#x estimated_card_hz=%ju best_effort=1 pin_measured=0",
	    requested, (uintmax_t)ciu, (uintmax_t)(ciu / 2), div, src, ena,
	    width, uhs, (uintmax_t)dwmmc_card_clock(ciu / 2, div, src, ena));
	return (sysctl_handle_string(oidp, text, 0, req));
}

static int
rockchip_dwmmc_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Synopsys DesignWare Mobile "
	    "Storage Host Controller (RockChip)");

	return (BUS_PROBE_VENDOR);
}

#define RK3528_SDMMC_SAMPLE	0x60028
#define RK3528_PHASE_STEP	15
#define RK3528_PHASE_POINTS	(360 / RK3528_PHASE_STEP)
#define RK3528_RESYNC_PER_SBE	4
#define RK3528_RESYNC_PER_SCAN	8

static int
rk3528_sd_tuning_probe(struct dwmmc_softc *sc, uint64_t rate, unsigned phase)
{
	/* The 64-byte, four-bit tuning block specified for SD CMD19. */
	static const char pattern[] =
	    "\xff\x0f\xff\x00\xff\xcc\xc3\xcc\xc3\x3c\xcc\xff\xfe\xff\xfe\xef"
	    "\xff\xdf\xff\xdd\xff\xfb\xff\xfb\xbf\xff\x7f\xff\x77\xf7\xbd\xef"
	    "\xff\xf0\xff\xf0\x0f\xfc\xcc\x3c\xcc\x33\xcc\xcf\xff\xef\xff\xee"
	    "\xff\xfd\xff\xfd\xdf\xff\xbf\xff\xbb\xff\xf7\xff\xf7\x7f\x7b\xde";
	uint32_t block[16], taps, value;
	int error;

	/* Model the fine-delay element as 60 ps. */
	taps = MIN(((phase % 90) * 10000000000ULL + rate * 108) /
	    (rate * 216), 255);
	value = phase / 90 | (taps << 2) | (taps != 0 ? 1 << 10 : 0);
	error = SYSCON_WRITE_4(sc->tuning_grf, RK3528_SDMMC_SAMPLE,
	    (0x7ffu << 17) | (value << 1));
	if (error != 0)
		return (EIO);
	error = dwmmc_read_tuning_block(sc, block);
	if (error != 0)
		return (error);
	return (memcmp(block, pattern, sizeof(block)) == 0 ? 0 : EILSEQ);
}

static int
rk3528_sd_scan(struct dwmmc_softc *sc)
{
	bool good[RK3528_PHASE_POINTS];
	unsigned attempts, best, length, phase, run, safe, total;
	uint64_t rate;
	int error;

	if (clk_get_freq(sc->ciu, &rate) != 0 || rate < 2)
		return (EIO);
	rate /= 2;
	run = safe = total = 0;
	phase = 0;
	for (unsigned i = 0; i < nitems(good); i++) {
		error = rk3528_sd_tuning_probe(sc, rate, i * RK3528_PHASE_STEP);
		if (error == EAGAIN) {
			/*
			 * Resume only after a matching block at the center
			 * of the longest passing run seen so far.
			 */
			if (safe == 0)
				return (ETIMEDOUT);
			attempts = 0;
			do {
				if (attempts == RK3528_RESYNC_PER_SBE ||
				    total == RK3528_RESYNC_PER_SCAN)
					return (ETIMEDOUT);
				attempts++;
				total++;
				DELAY(1000);
				error = rk3528_sd_tuning_probe(sc, rate, phase);
				if (error != 0 && error != EAGAIN &&
				    error != EILSEQ && error != ETIMEDOUT)
					return (error);
			} while (error != 0);
			/* Do not count the failed phase as a passing tap. */
			error = EILSEQ;
		}
		if (error != 0 && error != EILSEQ && error != ETIMEDOUT)
			return (error);
		good[i] = error == 0;
		run = good[i] ? run + 1 : 0;
		if (run > safe) {
			safe = run;
			phase = (i - run / 2) * RK3528_PHASE_STEP;
		}
	}
	best = length = 0;
	for (unsigned i = 0; i < nitems(good); i++) {
		for (run = 0; run < nitems(good) &&
		    good[(i + run) % nitems(good)]; run++)
			;
		if (run > length) {
			best = i;
			length = run;
		}
	}
	if (length == 0)
		return (EIO);
	phase = length == nitems(good) ? 90 :
	    (best + (length - 1) / 2) % nitems(good) * RK3528_PHASE_STEP;
	for (int i = 0; i < 3; i++) {
		error = rk3528_sd_tuning_probe(sc, rate, phase);
		if (error == EAGAIN)
			return (ETIMEDOUT);
		if (error != 0)
			return (error);
	}
	if (bootverbose)
		device_printf(sc->dev, "CMD19 sample phase %u, %u passing points\n",
		    phase, length);
	return (0);
}

static int
rk3528_sd_tune(struct dwmmc_softc *sc)
{
	const uint32_t mask = 0x7ffu << 1;
	uint32_t saved;
	int error;

	/* A failed sweep must not leave the last tap selected for CMD6. */
	saved = SYSCON_READ_4(sc->tuning_grf, RK3528_SDMMC_SAMPLE) & mask;
	error = rk3528_sd_scan(sc);
	if (error == 0)
		return (0);
	if (SYSCON_WRITE_4(sc->tuning_grf, RK3528_SDMMC_SAMPLE,
	    (mask << 16) | saved) != 0 ||
	    (SYSCON_READ_4(sc->tuning_grf, RK3528_SDMMC_SAMPLE) & mask) != saved)
		return (EINVAL);
	return (error);
}

static int
rk3528_sd_signal_voltage(struct dwmmc_softc *sc, bool low_voltage)
{
	return (gpio_pin_set_active(sc->signal_gpio, low_voltage));
}

static int
rockchip_dwmmc_attach(device_t dev)
{
	struct dwmmc_softc *sc;
	int type;
	int rc;

	sc = device_get_softc(dev);
	sc->hwtype = HWTYPE_ROCKCHIP;
	type = ofw_bus_search_compatible(dev, compat_data)->ocd_data;

	switch (type) {
	case RK2928:
		sc->use_pio = 1;
		break;
	case RK3528:
		/* Keep PIO unless IDMAC is explicitly requested. */
		sc->use_pio = !OF_hasprop(ofw_bus_get_node(dev),
		    "freebsd,use-idmac");
		break;
	}

	if (type == RK3528 && OF_hasprop(ofw_bus_get_node(dev),
	    "freebsd,sd-vqmmc-gpios")) {
		rc = gpio_pin_get_by_ofw_property(dev, ofw_bus_get_node(dev),
		    "freebsd,sd-vqmmc-gpios", &sc->signal_gpio);
		if (rc != 0)
			return (rc);
		rc = gpio_pin_set_active(sc->signal_gpio, false);
		if (rc == 0)
			rc = gpio_pin_setflags(sc->signal_gpio, GPIO_PIN_OUTPUT);
		if (rc != 0) {
			gpio_pin_release(sc->signal_gpio);
			return (rc);
		}
		sc->set_signal_voltage = rk3528_sd_signal_voltage;
		if (syscon_get_by_ofw_property(dev, 0, "rockchip,grf",
		    &sc->tuning_grf) == 0)
			sc->tune = rk3528_sd_tune;
	}
	sc->update_ios = &dwmmc_rockchip_update_ios;
	rc = dwmmc_attach(dev);
	if (rc != 0 && sc->signal_gpio != NULL) {
		gpio_pin_release(sc->signal_gpio);
		sc->signal_gpio = NULL;
	}

	if (rc == 0 && type == RK3528)
		SYSCTL_ADD_PROC(device_get_sysctl_ctx(dev),
		    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
		    "clock_snapshot", CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_MPSAFE,
		    sc, 0, rk3528_sd_clock_snapshot, "A", "SD clock configuration");

	/*
	 * Note: It's not that the controller doesn't support HS200,
	 *       it's that FreeBSD doesn't support tuning.
	 *       If someone implemented tuning, this could work.
	 */
	device_printf(dev, "Disabling HS200+ (tuning code not written)\n");
	sc->host.caps &= ~(MMC_CAP_MMC_HS200 | MMC_CAP_MMC_HS400);

	return (rc);
}

static int
dwmmc_rockchip_update_ios(struct dwmmc_softc *sc, struct mmc_ios *ios)
{
	unsigned int clock;
	int error;

	if (ios->clock && ios->clock != sc->bus_hz) {
		sc->bus_hz = clock = ios->clock;
		/* Set the MMC clock. */
		if (sc->ciu) {
			/* 
			 * Apparently you need to set the ciu clock to
			 * the double of bus_hz
			 */
			error = clk_set_freq(sc->ciu, clock * 2,
			    CLK_SET_ROUND_DOWN);
			if (error != 0) {
				device_printf(sc->dev,
				    "failed to set frequency to %u Hz: %d\n",
				    clock, error);
				return (error);
			}
		}
	}
	return (0);
}

static int
rockchip_dwmmc_detach(device_t dev)
{
	struct dwmmc_softc *sc = device_get_softc(dev);
	int error;

	error = dwmmc_detach(dev);
	if (error == 0 && sc->signal_gpio != NULL) {
		gpio_pin_release(sc->signal_gpio);
		sc->signal_gpio = NULL;
	}
	return (error);
}

static device_method_t rockchip_dwmmc_methods[] = {
	/* bus interface */
	DEVMETHOD(device_probe, rockchip_dwmmc_probe),
	DEVMETHOD(device_attach, rockchip_dwmmc_attach),
	DEVMETHOD(device_detach, rockchip_dwmmc_detach),

	DEVMETHOD_END
};

DEFINE_CLASS_1(rockchip_dwmmc, rockchip_dwmmc_driver, rockchip_dwmmc_methods,
    sizeof(struct dwmmc_softc), dwmmc_driver);

DRIVER_MODULE(rockchip_dwmmc, simplebus, rockchip_dwmmc_driver, 0, 0);
DRIVER_MODULE(rockchip_dwmmc, ofwbus, rockchip_dwmmc_driver, NULL, NULL);
#ifndef MMCCAM
MMC_DECLARE_BRIDGE(rockchip_dwmmc);
#endif
