/*-
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
/* RK3528 SARADC v2: bounded, polled single-channel conversions. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/sbuf.h>
#include <sys/sysctl.h>

#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/regulator/regulator.h>

#define ADC_CONV      0x00
#define ADC_PD_DELAY  0x04
#define ADC_DAS_DELAY 0x0c
#define ADC_INT_EN    0x104
#define ADC_INT_ST    0x110
#define ADC_DATA0     0x120
#define ADC_CHANNELS  4
#define ADC_SINGLE    0x30
#define ADC_CONV_MASK 0x3f

struct rk3528_saradc_softc {
	struct resource *res;
	struct mtx lock;
	clk_t clocks[2];
	bool enabled[2];
	hwreset_array_t resets;
	regulator_t vref_supply;
	bool vref_enabled;
	uint64_t frequency, conversions, timeouts;
	uint32_t vref;
};

static int
rk3528_saradc_reset(struct rk3528_saradc_softc *sc)
{
	int error = hwreset_array_assert(sc->resets);
	if (error != 0)
		return (error);
	DELAY(15);
	return (hwreset_array_deassert(sc->resets));
}

static int
rk3528_saradc_sample(struct rk3528_saradc_softc *sc, unsigned channel,
    unsigned *raw)
{
	int error;
	KASSERT(channel < ADC_CHANNELS, ("invalid SARADC channel %u", channel));
	/* Reset the ADC APB block before each conversion. */
	error = rk3528_saradc_reset(sc);
	if (error != 0)
		return (error);
	bus_write_4(sc->res, ADC_DAS_DELAY, 0x0c);
	bus_write_4(sc->res, ADC_PD_DELAY, 0x20);
	bus_write_4(sc->res, ADC_INT_ST, 1);
	bus_write_4(sc->res, ADC_INT_EN, 0x00010001);
	bus_write_4(sc->res, ADC_CONV,
	    (ADC_CONV_MASK << 16) | ADC_SINGLE | channel);
	for (unsigned i = 0; i < 5000; i++) {
		if (bus_read_4(sc->res, ADC_INT_ST) & 1) {
			*raw = bus_read_4(sc->res,
			    ADC_DATA0 + channel * sizeof(uint32_t)) & 0x3ff;
			bus_write_4(sc->res, ADC_INT_ST, 1);
			bus_write_4(sc->res, ADC_INT_EN, 0x00010000);
			sc->conversions++;
			return (0);
		}
		DELAY(10);
	}
	sc->timeouts++;
	(void)rk3528_saradc_reset(sc);
	bus_write_4(sc->res, ADC_INT_EN, 0x00010000);
	bus_write_4(sc->res, ADC_INT_ST, 1);
	return (ETIMEDOUT);
}

static int
rk3528_saradc_snapshot(SYSCTL_HANDLER_ARGS)
{
	struct rk3528_saradc_softc *sc = arg1;
	struct sbuf *sb;
	unsigned channel, raw, uv;
	int error;

	channel = arg2;
	sb = sbuf_new_for_sysctl(NULL, NULL, 256, req);
	if (sb == NULL)
		return (ENOMEM);
	mtx_lock(&sc->lock);
	error = rk3528_saradc_sample(sc, channel, &raw);
	if (error == 0) {
		uv = (uint64_t)raw * sc->vref / 1024;
		sbuf_printf(sb, "channel=%u raw=%u microvolts=%u", channel,
		    raw, uv);
		sbuf_printf(sb,
		    " conversions=%ju timeouts=%ju clock_hz=%ju int_en=%#x pending=%#x",
		    (uintmax_t)sc->conversions,
		    (uintmax_t)sc->timeouts, (uintmax_t)sc->frequency,
		    bus_read_4(sc->res, ADC_INT_EN),
		    bus_read_4(sc->res, ADC_INT_ST));
	}
	mtx_unlock(&sc->lock);
	if (error == 0)
		error = sbuf_finish(sb);
	sbuf_delete(sb);
	return (error);
}

static int
rk3528_saradc_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "rockchip,rk3528-saradc"))
		return (ENXIO);
	device_set_desc(dev, "RK3528 SARADC");
	return (BUS_PROBE_DEFAULT);
}

static int
rk3528_saradc_attach(device_t dev)
{
	struct rk3528_saradc_softc *sc = device_get_softc(dev);
	static const char *names[] = { "saradc", "apb_pclk" };
	static const char * const channels[ADC_CHANNELS] = {
		"channel0", "channel1", "channel2", "channel3",
	};
	phandle_t node;
	unsigned raw;
	int error, rid = 0, voltage;

	node = ofw_bus_get_node(dev);
	mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_DEF);
	error = regulator_get_by_ofw_property(dev, node, "vref-supply",
	    &sc->vref_supply);
	if (error != 0)
		goto fail;
	error = regulator_enable(sc->vref_supply);
	if (error != 0)
		goto fail;
	sc->vref_enabled = true;
	error = regulator_get_voltage(sc->vref_supply, &voltage);
	if (error != 0)
		goto fail;
	if (voltage <= 0) {
		error = EINVAL;
		goto fail;
	}
	sc->vref = voltage;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		error = ENXIO;
		goto fail;
	}
	if (rman_get_size(sc->res) < ADC_DATA0 + ADC_CHANNELS * sizeof(uint32_t)) {
		error = ENXIO;
		goto fail;
	}
	for (unsigned i = 0; i < nitems(names); i++) {
		error = clk_get_by_ofw_name(dev, 0, names[i], &sc->clocks[i]);
		if (error != 0)
			goto fail;
		error = clk_enable(sc->clocks[i]);
		if (error != 0)
			goto fail;
		sc->enabled[i] = true;
	}
	/* CLKSEL74 has a three-bit divisor: 24MHz / 8 is the minimum. */
	error = clk_set_freq(sc->clocks[0], 3000000, 0);
	if (error == 0)
		error = clk_get_freq(sc->clocks[0], &sc->frequency);
	if (error != 0)
		goto fail;
	if (sc->frequency != 3000000) {
		error = EINVAL;
		goto fail;
	}
	error = hwreset_array_get_ofw(dev, 0, &sc->resets);
	if (error != 0)
		goto fail;
	error = rk3528_saradc_sample(sc, 0, &raw);
	if (error != 0)
		goto fail;
	for (unsigned channel = 0; channel < ADC_CHANNELS; channel++) {
		SYSCTL_ADD_PROC(device_get_sysctl_ctx(dev),
		    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
		    channels[channel],
		    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, channel,
		    rk3528_saradc_snapshot, "A", "SARADC channel sample");
	}
	device_printf(dev, "4 channels, 10-bit, polled at %ju Hz; ADC0 raw=%u\n",
	    (uintmax_t)sc->frequency, raw);
	return (0);
fail:
	if (sc->resets != NULL)
		hwreset_array_release(sc->resets);
	for (unsigned i = 0; i < nitems(names); i++) {
		if (sc->enabled[i])
			clk_disable(sc->clocks[i]);
		if (sc->clocks[i] != NULL)
			clk_release(sc->clocks[i]);
	}
	if (sc->res != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->res);
	if (sc->vref_enabled)
		regulator_disable(sc->vref_supply);
	if (sc->vref_supply != NULL)
		regulator_release(sc->vref_supply);
	mtx_destroy(&sc->lock);
	device_printf(dev, "SARADC initialization failed: %d\n", error);
	return (error);
}
static int
rk3528_saradc_detach(device_t dev)
{
	return (EBUSY);
}
static device_method_t rk3528_saradc_methods[] = {
	DEVMETHOD(device_probe, rk3528_saradc_probe),
	DEVMETHOD(device_attach, rk3528_saradc_attach),
	DEVMETHOD(device_detach, rk3528_saradc_detach),
	DEVMETHOD_END
};
static driver_t rk3528_saradc_driver = {
	"rk3528_saradc", rk3528_saradc_methods,
	sizeof(struct rk3528_saradc_softc)
};
DRIVER_MODULE(rk3528_saradc, simplebus, rk3528_saradc_driver, 0, 0);
