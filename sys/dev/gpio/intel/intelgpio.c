/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Beckhoff Automation GmbH & Co. KG
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/bus.h>
#include <sys/eventhandler.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <machine/resource.h>

#include <contrib/dev/acpica/include/acpi.h>
#include <contrib/dev/acpica/include/accommon.h>

#include <dev/acpica/acpivar.h>
#include <dev/gpio/gpiobusvar.h>

#include "intelgpio.h"
#include "gt911_gpio.h"

#include "gpio_if.h"
#include "opt_acpi.h"

#define INTELGPIO_LOCK(_sc)   mtx_lock_spin(&(_sc)->sc_mtx)
#define INTELGPIO_UNLOCK(_sc) mtx_unlock_spin(&(_sc)->sc_mtx)
#define INTELGPIO_LOCK_INIT(_sc)                                     \
	mtx_init(&(_sc)->sc_mtx, device_get_nameunit((_sc)->sc_dev), \
	    "intelgpio", MTX_SPIN)
#define INTELGPIO_LOCK_DESTROY(_sc) mtx_destroy(&(_sc)->sc_mtx)

static int
intelgpio_gpio_to_pad(struct intelgpio_softc *sc, uint32_t pin,
    struct resource **res, bus_size_t *pad_off,
    const struct intelgpio_padgroup **pgp)
{
	const struct intelgpio_platform *plat = sc->sc_plat;
	const struct intelgpio_community *com;
	const struct intelgpio_padgroup *pg;
	int i, j, offset, local_pad;

	for (i = 0; i < plat->ncommunities; i++) {
		com = &plat->communities[i];
		for (j = 0; j < com->ngroups; j++) {
			pg = &com->groups[j];
			if (pg->gpio_base == INTELGPIO_GPIO_NOMAP)
				continue;
			if (pin >= pg->gpio_base &&
			    pin < pg->gpio_base + pg->npads) {
				if (res != NULL)
					*res = sc->sc_mem_res[i];
				if (pad_off != NULL) {
					offset = pin - pg->gpio_base;
					local_pad = (pg->first_pad + offset) -
					    com->groups[0].first_pad;
					*pad_off = sc->sc_padbar[i] +
					    (local_pad * INTELGPIO_PAD_SIZE);
				}
				if (pgp != NULL)
					*pgp = pg;
				return (0);
			}
		}
	}
	return (-1);
}

static device_t
intelgpio_get_bus(device_t dev)
{
	struct intelgpio_softc *sc;

	sc = device_get_softc(dev);
	return (sc->sc_busdev);
}

static int
intelgpio_pin_max(device_t dev, int *maxpin)
{
	struct intelgpio_softc *sc;
	const struct intelgpio_platform *plat;
	const struct intelgpio_community *com;
	const struct intelgpio_padgroup *pg;
	int i, j;

	if (maxpin == NULL)
		return (EINVAL);

	sc = device_get_softc(dev);
	plat = sc->sc_plat;

	/* Find the last group with a valid gpio_base, skipping NOMAP */
	*maxpin = 0;
	for (i = 0; i < plat->ncommunities; i++) {
		com = &plat->communities[i];
		for (j = 0; j < com->ngroups; j++) {
			pg = &com->groups[j];
			if (pg->gpio_base == INTELGPIO_GPIO_NOMAP)
				continue;
			*maxpin = pg->gpio_base + (pg->npads - 1);
		}
	}
	return (0);
}

static int
intelgpio_pin_getname(device_t dev, uint32_t pin, char *name)
{
	struct intelgpio_softc *sc;
	const struct intelgpio_padgroup *pg;
	int offset;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, NULL, NULL, &pg) != 0)
		return (EINVAL);

	offset = pin - pg->gpio_base;
	snprintf(name, GPIOMAXNAME, "%s%d", pg->name, offset);
	return (0);
}

static int
intelgpio_pin_getcaps(device_t dev, uint32_t pin, uint32_t *caps)
{
	struct intelgpio_softc *sc;

	sc = device_get_softc(dev);

	/*
	 * The getcaps function is expected to return the capabilities
	 * of the pin. Validate that the pin number maps to an existing
	 * pad first.
	 */
	if (intelgpio_gpio_to_pad(sc, pin, NULL, NULL, NULL) != 0)
		return (EINVAL);

	*caps = GPIO_PIN_INPUT | GPIO_PIN_OUTPUT;
	return (0);
}

static int
intelgpio_pin_getflags(device_t dev, uint32_t pin, uint32_t *flags)
{
	struct intelgpio_softc *sc;
	struct resource *res;
	bus_size_t pad_off;
	uint32_t val;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, &res, &pad_off, NULL) != 0)
		return (EINVAL);
	if (res == NULL)
		return (EINVAL);

	*flags = 0;

	INTELGPIO_LOCK(sc);
	val = bus_read_4(res, pad_off);
	INTELGPIO_UNLOCK(sc);

	/*
	 * If the pad is not in GPIO mode (i.e. configured for a native
	 * function like PCIe, UART, I2C, etc.), report no flags. The pin
	 * cannot be used as GPIO without first switching it via setflags.
	 */
	if ((val & INTELGPIO_PADCFG0_PMODE_MASK) !=
	    INTELGPIO_PADCFG0_PMODE_GPIO)
		return (0);

	/*
	 * Report OUTPUT only if TX is explicitly enabled. Default to INPUT
	 * otherwise: a non-driving pin is considered an input from the user's
	 * perspective.
	 */
	if (!(val & INTELGPIO_PADCFG0_GPIOTXDIS))
		*flags = GPIO_PIN_OUTPUT;
	else
		*flags = GPIO_PIN_INPUT;

	return (0);
}

static int
intelgpio_pin_setflags(device_t dev, uint32_t pin, uint32_t flags)
{
	struct intelgpio_softc *sc;
	struct resource *res;
	bus_size_t pad_off;
	uint32_t val;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, &res, &pad_off, NULL) != 0)
		return (EINVAL);
	if (res == NULL)
		return (EINVAL);

	/*
	 * We currently only support input and output, not both simultaneously
	 */
	if (flags & ~(GPIO_PIN_INPUT | GPIO_PIN_OUTPUT))
		return (EINVAL);
	if ((flags & GPIO_PIN_INPUT) && (flags & GPIO_PIN_OUTPUT))
		return (EINVAL);

	INTELGPIO_LOCK(sc);
	val = bus_read_4(res, pad_off);

	/*
	 * Switch the pad to GPIO mode. Intel pads can operate in different
	 * modes (native function 1-15 or GPIO). Since setflags is only called
	 * when userspace or a consumer explicitly wants to use the pin as a
	 * GPIO, we force the pad into GPIO mode here so the direction bits
	 * (TXDIS/RXDIS) below take effect.
	 */
	val &= ~INTELGPIO_PADCFG0_PMODE_MASK;
	val |= INTELGPIO_PADCFG0_PMODE_GPIO;

	if (flags & GPIO_PIN_INPUT)
		val &= ~INTELGPIO_PADCFG0_GPIORXDIS;
	else
		val |= INTELGPIO_PADCFG0_GPIORXDIS;

	if (flags & GPIO_PIN_OUTPUT)
		val &= ~INTELGPIO_PADCFG0_GPIOTXDIS;
	else
		val |= INTELGPIO_PADCFG0_GPIOTXDIS;

	bus_write_4(res, pad_off, val);
	INTELGPIO_UNLOCK(sc);

	return (0);
}

static int
intelgpio_pin_get(device_t dev, uint32_t pin, unsigned int *value)
{
	struct intelgpio_softc *sc;
	struct resource *res;
	bus_size_t pad_off;
	uint32_t val;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, &res, &pad_off, NULL) != 0)
		return (EINVAL);
	if (res == NULL)
		return (EINVAL);

	INTELGPIO_LOCK(sc);
	val = bus_read_4(res, pad_off);
	INTELGPIO_UNLOCK(sc);

	*value = (val & INTELGPIO_PADCFG0_GPIORXSTATE) ?
	    GPIO_PIN_HIGH : GPIO_PIN_LOW;

	return (0);
}

static int
intelgpio_pin_set(device_t dev, uint32_t pin, unsigned int value)
{
	struct intelgpio_softc *sc;
	struct resource *res;
	bus_size_t pad_off;
	uint32_t val;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, &res, &pad_off, NULL) != 0)
		return (EINVAL);
	if (res == NULL)
		return (EINVAL);

	INTELGPIO_LOCK(sc);
	val = bus_read_4(res, pad_off);
	if (value == GPIO_PIN_LOW)
		val &= ~INTELGPIO_PADCFG0_GPIOTXSTATE;
	else
		val |= INTELGPIO_PADCFG0_GPIOTXSTATE;
	bus_write_4(res, pad_off, val);
	INTELGPIO_UNLOCK(sc);

	return (0);
}

static int
intelgpio_pin_toggle(device_t dev, uint32_t pin)
{
	struct intelgpio_softc *sc;
	struct resource *res;
	bus_size_t pad_off;
	uint32_t val;

	sc = device_get_softc(dev);
	if (intelgpio_gpio_to_pad(sc, pin, &res, &pad_off, NULL) != 0)
		return (EINVAL);
	if (res == NULL)
		return (EINVAL);

	INTELGPIO_LOCK(sc);
	val = bus_read_4(res, pad_off);
	val ^= INTELGPIO_PADCFG0_GPIOTXSTATE;
	bus_write_4(res, pad_off, val);
	INTELGPIO_UNLOCK(sc);

	return (0);
}

int
intelgpio_probe(device_t dev, const struct intelgpio_platform *plat)
{
	int rv;

	if (acpi_disabled("intelgpio"))
		return (ENXIO);

	rv = ACPI_ID_PROBE(device_get_parent(dev), dev, plat->hids, NULL);
	if (rv <= 0)
		device_set_desc(dev, plat->desc);
	return (rv);
}

/*
 * Alder Lake-N test only: GPP_D is group 3 in community 1.
 * Dispatch only GPP_D3 to the experimental GT911 consumer.
 */
#define	ADLN_GPP_D3		195
#define	ADLN_GPP_D3_BIT		(1U << 3)
#define	ADLN_PAD_OWN		0x03c
#define	ADLN_PADCFGLOCK		0x098
#define	ADLN_HOSTSW_OWN		0x0bc
#define	ADLN_GPI_IS		0x10c
#define	ADLN_GPI_IE		0x12c
#define	ADLN_RXINV		(1U << 23)
#define	ADLN_RXEV_MASK		(3U << 25)
#define	ADLN_RXEV_EDGE		(1U << 25)
#define	ADLN_PAD_ROUTES		(0xfU << 17)
#define	ADLN_PAD_STATE		3U

static int
intelgpio_test_filter(void *arg)
{
	struct intelgpio_softc *sc = arg;
	struct resource *regs = sc->sc_test_regs;
	uint32_t pending;
	int result;

	INTELGPIO_LOCK(sc);
	sc->sc_test_parent++;
	pending = bus_read_4(regs, ADLN_GPI_IS) &
	    bus_read_4(regs, ADLN_GPI_IE);
	if (sc->sc_test_armed && (pending & ADLN_GPP_D3_BIT) != 0) {
		bus_write_4(regs, ADLN_GPI_IS, ADLN_GPP_D3_BIT);
		/* Flush the posted status clear before the parent is EOI'd. */
		if (sc->sc_test_flush != 0)
			(void)bus_read_4(regs, ADLN_GPI_IS);
		sc->sc_test_count++;
		result = sc->sc_test_delivery ? FILTER_SCHEDULE_THREAD :
		    FILTER_HANDLED;
		INTELGPIO_UNLOCK(sc);
		return (result);
	}
	if (pending != 0)
		sc->sc_test_other++;
	else
		sc->sc_test_empty++;
	INTELGPIO_UNLOCK(sc);
	return (FILTER_STRAY);
}

static void
intelgpio_test_intr(void *arg)
{
	struct intelgpio_softc *sc = arg;

	EVENTHANDLER_INVOKE(adln_gt911_irq, acpi_get_handle(sc->sc_dev));
}

static void
intelgpio_test_query(void *arg, ACPI_HANDLE handle, bool *available)
{
	struct intelgpio_softc *sc = arg;

	if (handle == acpi_get_handle(sc->sc_dev)) {
		INTELGPIO_LOCK(sc);
		*available = sc->sc_test_armed;
		sc->sc_test_delivery = *available;
		INTELGPIO_UNLOCK(sc);
	}
}

static void
intelgpio_test_stop(struct intelgpio_softc *sc)
{
	struct resource *regs = sc->sc_test_regs;
	uint32_t cfg;

	if (sc->sc_test_query != NULL) {
		EVENTHANDLER_DEREGISTER(adln_gt911_query, sc->sc_test_query);
		sc->sc_test_query = NULL;
	}
	if (sc->sc_test_armed) {
		INTELGPIO_LOCK(sc);
		bus_write_4(regs, ADLN_GPI_IE,
		    bus_read_4(regs, ADLN_GPI_IE) & ~ADLN_GPP_D3_BIT);
		bus_write_4(regs, ADLN_GPI_IS, ADLN_GPP_D3_BIT);
		/* Complete both writes before tearing down the parent handler. */
		(void)bus_read_4(regs, ADLN_GPI_IS);
		sc->sc_test_armed = false;
		cfg = bus_read_4(regs, sc->sc_test_pad);
		/* Do not overwrite intervening firmware pad changes. */
		if ((cfg & ~ADLN_PAD_STATE) == sc->sc_test_padcfg)
			bus_write_4(regs, sc->sc_test_pad,
			    sc->sc_test_saved_padcfg);
		INTELGPIO_UNLOCK(sc);
	}
	if (sc->sc_test_cookie != NULL) {
		bus_teardown_intr(sc->sc_dev, sc->sc_test_irq,
		    sc->sc_test_cookie);
		sc->sc_test_cookie = NULL;
		EVENTHANDLER_INVOKE(adln_gt911_lost,
		    acpi_get_handle(sc->sc_dev));
	}
	if (sc->sc_test_irq != NULL) {
		bus_release_resource(sc->sc_dev, SYS_RES_IRQ, 0,
		    sc->sc_test_irq);
		sc->sc_test_irq = NULL;
	}
}

static int
intelgpio_test_arm_locked(struct intelgpio_softc *sc)
{
	struct resource *regs = sc->sc_test_regs;
	uint32_t cfg, enable;

	cfg = bus_read_4(regs, sc->sc_test_pad);
	enable = bus_read_4(regs, ADLN_GPI_IE);
	bus_write_4(regs, sc->sc_test_pad, sc->sc_test_padcfg);
	if ((bus_read_4(regs, sc->sc_test_pad) & ~ADLN_PAD_STATE) !=
	    sc->sc_test_padcfg) {
		bus_write_4(regs, sc->sc_test_pad, cfg);
		return (EIO);
	}
	bus_write_4(regs, ADLN_GPI_IS, ADLN_GPP_D3_BIT);
	bus_write_4(regs, ADLN_GPI_IE, enable | ADLN_GPP_D3_BIT);
	if ((bus_read_4(regs, ADLN_GPI_IE) & ADLN_GPP_D3_BIT) == 0) {
		bus_write_4(regs, sc->sc_test_pad, cfg);
		return (EIO);
	}
	sc->sc_test_armed = true;
	return (0);
}

static int
intelgpio_test_start(struct intelgpio_softc *sc)
{
	device_t dev = sc->sc_dev;
	struct resource *regs;
	uint32_t cfg, own, host, lock;
	int error, rid;

	if (intelgpio_gpio_to_pad(sc, ADLN_GPP_D3, &regs,
	    &sc->sc_test_pad, NULL) != 0 || regs == NULL ||
	    regs != sc->sc_mem_res[1] || sc->sc_test_pad != 0xa70)
		return (ENXIO);
	sc->sc_test_regs = regs;
	own = bus_read_4(regs, ADLN_PAD_OWN);
	host = bus_read_4(regs, ADLN_HOSTSW_OWN);
	lock = bus_read_4(regs, ADLN_PADCFGLOCK);
	cfg = bus_read_4(regs, sc->sc_test_pad);
	device_printf(dev, "GPP_D3 PADCFG0=%#x PAD_OWN=%#x HOSTSW_OWN=%#x LOCK=%#x\n",
	    cfg, own, host, lock);

	/* Do not borrow ACPI-owned, locked, or actively driven pads. */
	if ((own & (0xfU << 12)) != 0 || (host & ADLN_GPP_D3_BIT) == 0 ||
	    (lock & ADLN_GPP_D3_BIT) != 0 ||
	    (cfg & INTELGPIO_PADCFG0_GPIOTXDIS) == 0)
		return (EBUSY);
	if ((bus_read_4(regs, ADLN_GPI_IE) & ADLN_GPP_D3_BIT) != 0)
		return (EBUSY);

	rid = 0;
	sc->sc_test_irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid,
	    RF_ACTIVE);
	if (sc->sc_test_irq == NULL)
		return (ENXIO);
	if (rman_get_start(sc->sc_test_irq) != 14) {
		error = ENXIO;
		goto fail;
	}
	error = bus_setup_intr(dev, sc->sc_test_irq, INTR_TYPE_MISC | INTR_MPSAFE,
	    intelgpio_test_filter, intelgpio_test_intr, sc,
	    &sc->sc_test_cookie);
	if (error != 0)
		goto fail;

	INTELGPIO_LOCK(sc);
	sc->sc_test_count = 0;
	sc->sc_test_parent = 0;
	sc->sc_test_empty = 0;
	sc->sc_test_other = 0;
	sc->sc_test_flush = 1;
	sc->sc_test_delivery = false;
	sc->sc_test_saved_padcfg = cfg;
	sc->sc_test_padcfg = (cfg & ~(INTELGPIO_PADCFG0_PMODE_MASK |
	    INTELGPIO_PADCFG0_GPIORXDIS | ADLN_PAD_ROUTES | ADLN_RXEV_MASK |
	    ADLN_PAD_STATE)) | ADLN_RXEV_EDGE | ADLN_RXINV;
	error = intelgpio_test_arm_locked(sc);
	INTELGPIO_UNLOCK(sc);
	if (error != 0)
		goto fail;
	sc->sc_test_query = EVENTHANDLER_REGISTER(adln_gt911_query,
	    intelgpio_test_query, sc, EVENTHANDLER_PRI_ANY);
	if (sc->sc_test_query == NULL) {
		error = ENOMEM;
		goto fail;
	}
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "gpp_d3_falling", CTLFLAG_RD, &sc->sc_test_count,
	    "GPP_D3 falling-edge interrupts");
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "gpp_d3_parent", CTLFLAG_RD, &sc->sc_test_parent,
	    "Parent filter invocations");
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "gpp_d3_empty", CTLFLAG_RD, &sc->sc_test_empty,
	    "Parent interrupts with no enabled GPP_D pending bits");
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "gpp_d3_other", CTLFLAG_RD, &sc->sc_test_other,
	    "Parent interrupts with other GPP_D bits pending");
	SYSCTL_ADD_INT(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "gpp_d3_ack_flush", CTLFLAG_RW, &sc->sc_test_flush, 0,
	    "Read back GPI_IS after acknowledging GPP_D3");
	device_printf(dev, "dispatching GPP_D3 falling edges on IRQ 14\n");
	EVENTHANDLER_INVOKE(adln_gt911_ready, acpi_get_handle(dev));
	return (0);

fail:
	intelgpio_test_stop(sc);
	return (error);
}

static int
intelgpio_detach(device_t dev)
{
	struct intelgpio_softc *sc;
	int error, i;

	sc = device_get_softc(dev);

	if (sc->sc_busdev != NULL) {
		error = gpiobus_detach_bus(dev);
		if (error != 0)
			return (error);
		sc->sc_busdev = NULL;
	}
	intelgpio_test_stop(sc);

	for (i = 0; i < sc->sc_plat->ncommunities; i++) {
		if (sc->sc_mem_res[i] != NULL)
			bus_release_resource(dev, SYS_RES_MEMORY, i,
			    sc->sc_mem_res[i]);
	}

	INTELGPIO_LOCK_DESTROY(sc);
	return (0);
}

int
intelgpio_attach(device_t dev, const struct intelgpio_platform *plat)
{
	struct intelgpio_softc *sc;
	bool have_res;
	int error, i, test;

	sc = device_get_softc(dev);
	sc->sc_dev = dev;
	sc->sc_plat = plat;

	KASSERT(plat->ncommunities <= INTELGPIO_MAX_COMMUNITIES,
	    ("too many communities: %d > %d", plat->ncommunities,
		INTELGPIO_MAX_COMMUNITIES));

	INTELGPIO_LOCK_INIT(sc);

	have_res = false;
	for (i = 0; i < plat->ncommunities; i++) {
		sc->sc_mem_res[i] = bus_alloc_resource_any(dev, SYS_RES_MEMORY,
		    &i, RF_ACTIVE);
		if (sc->sc_mem_res[i] == NULL) {
			device_printf(dev,
			    "failed to allocate memory resource "
			    "for community %d\n",
			    i);
			continue;
		}
		sc->sc_padbar[i] = bus_read_4(sc->sc_mem_res[i],
		    INTELGPIO_PADBAR_REG);
		have_res = true;
	}

	if (!have_res) {
		device_printf(dev, "no memory resources found\n");
		INTELGPIO_LOCK_DESTROY(sc);
		return (ENXIO);
	}

	sc->sc_busdev = gpiobus_add_bus(dev);
	if (sc->sc_busdev == NULL) {
		device_printf(dev, "failed to add gpiobus\n");
		intelgpio_detach(dev);
		return (ENXIO);
	}

	bus_attach_children(dev);

	if (plat->test_gpp_d3 && resource_int_value(device_get_name(dev),
	    device_get_unit(dev), "test_gpp_d3", &test) == 0 && test != 0) {
		error = intelgpio_test_start(sc);
		if (error != 0)
			device_printf(dev, "GPP_D3 IRQ test unavailable: %d\n",
			    error);
	}

	return (0);
}


static int
intelgpio_suspend(device_t dev)
{
	struct intelgpio_softc *sc = device_get_softc(dev);
	struct resource *regs;
	int error;

	error = bus_generic_suspend(dev);
	if (error != 0 || sc->sc_test_cookie == NULL)
		return (error);
	regs = sc->sc_test_regs;
	INTELGPIO_LOCK(sc);
	sc->sc_test_armed = false;
	bus_write_4(regs, ADLN_GPI_IE,
	    bus_read_4(regs, ADLN_GPI_IE) & ~ADLN_GPP_D3_BIT);
	bus_write_4(regs, ADLN_GPI_IS, ADLN_GPP_D3_BIT);
	(void)bus_read_4(regs, ADLN_GPI_IS);
	INTELGPIO_UNLOCK(sc);
	return (0);
}

static int
intelgpio_resume(device_t dev)
{
	struct intelgpio_softc *sc = device_get_softc(dev);
	struct resource *regs;
	int error;

	if (sc->sc_test_cookie != NULL) {
		regs = sc->sc_test_regs;
		INTELGPIO_LOCK(sc);
		if ((bus_read_4(regs, ADLN_PAD_OWN) & (0xfU << 12)) != 0 ||
		    (bus_read_4(regs, ADLN_HOSTSW_OWN) & ADLN_GPP_D3_BIT) == 0 ||
		    (bus_read_4(regs, ADLN_PADCFGLOCK) & ADLN_GPP_D3_BIT) != 0 ||
		    (bus_read_4(regs, sc->sc_test_pad) &
		    INTELGPIO_PADCFG0_GPIOTXDIS) == 0)
			error = EBUSY;
		else
			error = intelgpio_test_arm_locked(sc);
		INTELGPIO_UNLOCK(sc);
		if (error != 0) {
			device_printf(dev, "cannot restore GPP_D3 IRQ: %d\n",
			    error);
			intelgpio_test_stop(sc);
		} else {
			device_printf(dev, "restored GPP_D3 IRQ on resume\n");
			EVENTHANDLER_INVOKE(adln_gt911_ready,
			    acpi_get_handle(dev));
		}
	}
	return (bus_generic_resume(dev));
}

static device_method_t intelgpio_methods[] = {
	DEVMETHOD(device_detach, intelgpio_detach),
	DEVMETHOD(device_suspend, intelgpio_suspend),
	DEVMETHOD(device_resume, intelgpio_resume),

	DEVMETHOD(gpio_get_bus, intelgpio_get_bus),
	DEVMETHOD(gpio_pin_max, intelgpio_pin_max),
	DEVMETHOD(gpio_pin_getname, intelgpio_pin_getname),
	DEVMETHOD(gpio_pin_getcaps, intelgpio_pin_getcaps),
	DEVMETHOD(gpio_pin_getflags, intelgpio_pin_getflags),
	DEVMETHOD(gpio_pin_setflags, intelgpio_pin_setflags),
	DEVMETHOD(gpio_pin_get, intelgpio_pin_get),
	DEVMETHOD(gpio_pin_set, intelgpio_pin_set),
	DEVMETHOD(gpio_pin_toggle, intelgpio_pin_toggle),

	DEVMETHOD_END
};

DEFINE_CLASS_0(intelgpio, intelgpio_driver, intelgpio_methods,
    sizeof(struct intelgpio_softc));
