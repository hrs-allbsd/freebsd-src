/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Goodix GT911 touchscreen.
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/taskqueue.h>

#include <contrib/dev/acpica/include/acpi.h>
#include <dev/acpica/acpivar.h>
#include <dev/evdev/evdev.h>
#include <dev/gpio/intel/gt911_gpio.h>
#include <dev/iicbus/iic.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#define	GT911_CONFIG		0x8047
#define	GT911_MODULE_SWITCH	0x804d
#define	GT911_IRQ_MODE_MASK	0x03
#define	GT911_IRQ_FALLING	0x01
#define	GT911_PRODUCT		0x8140
#define	GT911_REPORT		0x814e
#define	GT911_READY		0x80
#define	GT911_ID_MASK		0x0f
#define	GT911_SLOT_COUNT	16
#define	GT911_MAX_CONTACTS	5
#define	GT911_CONTACT_SIZE	8
#define	GT911_POLL_HZ		60

struct gt911_softc {
	device_t		dev;
	struct evdev_dev	*evdev;
	struct mtx		lock;
	struct timeout_task	poll;
	ACPI_HANDLE		irq_source;
	eventhandler_tag	irq_tag;
	eventhandler_tag	irq_lost_tag;
	eventhandler_tag	irq_ready_tag;
	sbintime_t		irq_deadline;
	u_long			irq_wakeups;
	u_long			poll_reads;
	bool			irq_mode;
	bool			stopping;
	bool			suspended;
	bool			swap_xy;
	bool			invert_x;
	bool			invert_y;
	uint16_t		width;
	uint16_t		height;
	uint8_t			max_contacts;
};

static int
gt911_read(device_t dev, uint16_t reg, void *data, uint16_t len)
{
	uint8_t offset[2];
	struct iic_msg msgs[2] = {
		{ .flags = IIC_M_WR | IIC_M_NOSTOP, .len = sizeof(offset),
		  .buf = offset },
		{ .flags = IIC_M_RD, .len = len, .buf = data },
	};

	be16enc(offset, reg);
	msgs[0].slave = msgs[1].slave = iicbus_get_addr(dev) << 1;
	return (iicbus_transfer_excl(dev, msgs, nitems(msgs), IIC_WAIT));
}

static int
gt911_ack(device_t dev)
{
	uint8_t data[3];
	struct iic_msg msg = { .flags = IIC_M_WR, .len = sizeof(data),
	    .buf = data };

	be16enc(data, GT911_REPORT);
	data[2] = 0;
	msg.slave = iicbus_get_addr(dev) << 1;
	return (iicbus_transfer_excl(dev, &msg, 1, IIC_WAIT));
}

static int
gt911_report(struct gt911_softc *sc)
{
	uint8_t buf[1 + GT911_MAX_CONTACTS * GT911_CONTACT_SIZE], *contact;
	union evdev_mt_slot slots[GT911_MAX_CONTACTS];
	unsigned int count, ids, i, x, y;
	int error;

	error = gt911_read(sc->dev, GT911_REPORT, buf,
	    1 + sc->max_contacts * GT911_CONTACT_SIZE);
	if (error != 0)
		return (error);
	if ((buf[0] & GT911_READY) == 0)
		return (EAGAIN);
	error = gt911_ack(sc->dev);
	if (error != 0)
		return (error);
	count = buf[0] & GT911_ID_MASK;
	if (count > sc->max_contacts)
		return (0);

	ids = 0;
	for (i = 0; i < count; i++) {
		contact = &buf[1 + i * GT911_CONTACT_SIZE];
		slots[i] = (union evdev_mt_slot){
			.id = contact[0] & GT911_ID_MASK,
			.x = le16dec(&contact[1]),
			.y = le16dec(&contact[3]),
		};
		if ((ids & (1U << slots[i].id)) != 0 ||
		    slots[i].x >= sc->width || slots[i].y >= sc->height)
			return (0);
		ids |= 1U << slots[i].id;

		x = slots[i].x;
		y = slots[i].y;
		/* Inversion hints refer to the axes after swapping. */
		if (sc->swap_xy) {
			slots[i].x = sc->invert_x ? sc->height - 1 - y : y;
			slots[i].y = sc->invert_y ? sc->width - 1 - x : x;
		} else {
			slots[i].x = sc->invert_x ? sc->width - 1 - x : x;
			slots[i].y = sc->invert_y ? sc->height - 1 - y : y;
		}
	}
	/* The four-bit contact ID keeps each active contact in a stable slot. */
	for (i = 0; i < count; i++)
		evdev_mt_push_slot(sc->evdev, slots[i].id, &slots[i]);
	evdev_sync(sc->evdev);
	return (0);
}

static void
gt911_poll(void *context, int pending)
{
	struct gt911_softc *sc = context;
	sbintime_t deadline;
	int error;

	mtx_lock(&sc->lock);
	if (sc->stopping || sc->suspended) {
		mtx_unlock(&sc->lock);
		return;
	}
	deadline = sc->irq_deadline;
	if (!sc->irq_mode)
		sc->poll_reads++;
	mtx_unlock(&sc->lock);

	error = gt911_report(sc);

	mtx_lock(&sc->lock);
	if (!sc->stopping && !sc->suspended) {
		if (!sc->irq_mode)
			taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll,
			    MAX(1, hz / GT911_POLL_HZ));
		else if (error != 0 && deadline == sc->irq_deadline &&
		    sbinuptime() < deadline)
			taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 1);
	}
	mtx_unlock(&sc->lock);
}

static void
gt911_irq(void *arg, ACPI_HANDLE source)
{
	struct gt911_softc *sc = arg;

	mtx_lock(&sc->lock);
	if (!sc->stopping && !sc->suspended && sc->irq_mode &&
	    sc->irq_source == source) {
		sc->irq_wakeups++;
		sc->irq_deadline = sbinuptime() + 20 * SBT_1MS;
		taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 0);
	}
	mtx_unlock(&sc->lock);
}

static void
gt911_irq_ready(void *arg, ACPI_HANDLE source)
{
	struct gt911_softc *sc = arg;
	bool available;

	mtx_lock(&sc->lock);
	if (!sc->stopping && !sc->suspended && !sc->irq_mode &&
	    sc->irq_source == source) {
		available = false;
		EVENTHANDLER_INVOKE(adln_gt911_query, source, &available);
		if (available) {
			sc->irq_mode = true;
			/* Drain a report already waiting at the handoff. */
			sc->irq_deadline = sbinuptime() + 20 * SBT_1MS;
			taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 0);
		}
	}
	mtx_unlock(&sc->lock);
}

static void
gt911_irq_lost(void *arg, ACPI_HANDLE source)
{
	struct gt911_softc *sc = arg;

	mtx_lock(&sc->lock);
	if (!sc->stopping && !sc->suspended && sc->irq_mode &&
	    sc->irq_source == source) {
		sc->irq_mode = false;
		taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 0);
	}
	mtx_unlock(&sc->lock);
}

static ACPI_STATUS
gt911_irq_resource(ACPI_RESOURCE *res, void *arg)
{
	struct gt911_softc *sc = arg;
	ACPI_RESOURCE_GPIO *gpio;

	if (res->Type != ACPI_RESOURCE_TYPE_GPIO)
		return (AE_OK);
	gpio = &res->Data.Gpio;
	if (gpio->ConnectionType == ACPI_RESOURCE_GPIO_TYPE_INT &&
	    gpio->PinTableLength == 1 && gpio->PinTable[0] == 195 &&
	    gpio->ResourceSource.StringPtr != NULL)
		AcpiGetHandle(ACPI_ROOT_OBJECT, gpio->ResourceSource.StringPtr,
		    &sc->irq_source);
	return (AE_OK);
}

static int
gt911_probe(device_t dev)
{
	ACPI_HANDLE handle;

	handle = acpi_get_handle(dev);
	if (handle == NULL || !acpi_MatchHid(handle, "GDIX1002"))
		return (ENXIO);
	device_set_desc(dev, "Goodix GT911 touchscreen");
	return (BUS_PROBE_DEFAULT);
}

static int
gt911_attach(device_t dev)
{
	struct gt911_softc *sc;
	const char *name;
	uint8_t config[6], id[6], module_switch;
	int error, unit, value, xmax, ymax;
	bool irq_mode, try_irq;

	if (gt911_read(dev, GT911_PRODUCT, id, sizeof(id)) != 0 ||
	    memcmp(id, "911", 4) != 0 ||
	    gt911_read(dev, GT911_CONFIG, config, sizeof(config)) != 0)
		return (ENXIO);
	sc = device_get_softc(dev);
	sc->dev = dev;
	sc->width = le16dec(&config[1]);
	sc->height = le16dec(&config[3]);
	sc->max_contacts = config[5] & GT911_ID_MASK;
	if (sc->width == 0 || sc->height == 0 || sc->max_contacts == 0 ||
	    sc->max_contacts > GT911_MAX_CONTACTS)
		return (ENXIO);

	name = device_get_name(dev);
	unit = device_get_unit(dev);
	sc->swap_xy = resource_int_value(name, unit, "swap_xy", &value) == 0 &&
	    value != 0;
	sc->invert_x = resource_int_value(name, unit, "invert_x", &value) == 0 &&
	    value != 0;
	sc->invert_y = resource_int_value(name, unit, "invert_y", &value) == 0 &&
	    value != 0;
	xmax = (sc->swap_xy ? sc->height : sc->width) - 1;
	ymax = (sc->swap_xy ? sc->width : sc->height) - 1;

	sc->evdev = evdev_alloc();
	evdev_set_name(sc->evdev, device_get_desc(dev));
	evdev_set_phys(sc->evdev, device_get_nameunit(dev));
	evdev_set_id(sc->evdev, BUS_I2C, 0, 0x0911, le16dec(&id[4]));
	evdev_support_prop(sc->evdev, INPUT_PROP_DIRECT);
	evdev_support_event(sc->evdev, EV_SYN);
	evdev_support_event(sc->evdev, EV_ABS);
	evdev_set_flag(sc->evdev, EVDEV_FLAG_MT_AUTOREL);
	evdev_set_flag(sc->evdev, EVDEV_FLAG_MT_STCOMPAT);
	evdev_support_abs(sc->evdev, ABS_MT_SLOT, 0, GT911_SLOT_COUNT - 1,
	    0, 0, 0);
	evdev_support_abs(sc->evdev, ABS_MT_TRACKING_ID, 0, 65535, 0, 0, 0);
	evdev_support_abs(sc->evdev, ABS_MT_POSITION_X, 0, xmax, 0, 0, 0);
	evdev_support_abs(sc->evdev, ABS_MT_POSITION_Y, 0, ymax, 0, 0, 0);
	error = evdev_register(sc->evdev);
	if (error != 0) {
		evdev_free(sc->evdev);
		return (error);
	}

	try_irq = resource_int_value(name, unit, "try_irq", &value) == 0 &&
	    value != 0;
	if (try_irq) {
		error = gt911_read(dev, GT911_MODULE_SWITCH, &module_switch,
		    sizeof(module_switch));
		if (error != 0) {
			device_printf(dev,
			    "cannot read interrupt mode (%d); polling\n", error);
			try_irq = false;
		} else if ((module_switch & GT911_IRQ_MODE_MASK) !=
		    GT911_IRQ_FALLING) {
			device_printf(dev,
			    "interrupt mode %#x does not match falling edge; polling\n",
			    module_switch & GT911_IRQ_MODE_MASK);
			try_irq = false;
		}
	}

	mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_DEF);
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->poll, 0, gt911_poll, sc);
	if (try_irq && ACPI_SUCCESS(AcpiWalkResources(acpi_get_handle(dev),
	    "_CRS", gt911_irq_resource, sc)) && sc->irq_source != NULL) {
		sc->irq_tag = EVENTHANDLER_REGISTER(adln_gt911_irq, gt911_irq,
		    sc, EVENTHANDLER_PRI_ANY);
		sc->irq_lost_tag = EVENTHANDLER_REGISTER(adln_gt911_lost,
		    gt911_irq_lost, sc, EVENTHANDLER_PRI_ANY);
		if (sc->irq_tag != NULL && sc->irq_lost_tag != NULL) {
			sc->irq_ready_tag = EVENTHANDLER_REGISTER(
			    adln_gt911_ready, gt911_irq_ready, sc,
			    EVENTHANDLER_PRI_ANY);
			gt911_irq_ready(sc, sc->irq_source);
		}
	}
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "irq_wakeups", CTLFLAG_RD, &sc->irq_wakeups, "IRQ notifications");
	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "poll_reads", CTLFLAG_RD, &sc->poll_reads, "Fallback poll reads");
	mtx_lock(&sc->lock);
	irq_mode = sc->irq_mode;
	if (!irq_mode)
		taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 1);
	mtx_unlock(&sc->lock);
	device_printf(dev, "firmware %#x, %ux%u, %u contacts (%s)\n",
	    le16dec(&id[4]), sc->width, sc->height, sc->max_contacts,
	    irq_mode ? "interrupt driven" : "polled");
	return (0);
}

static int
gt911_detach(device_t dev)
{
	struct gt911_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->lock);
	sc->stopping = true;
	mtx_unlock(&sc->lock);
	if (sc->irq_ready_tag != NULL)
		EVENTHANDLER_DEREGISTER(adln_gt911_ready, sc->irq_ready_tag);
	if (sc->irq_tag != NULL)
		EVENTHANDLER_DEREGISTER(adln_gt911_irq, sc->irq_tag);
	if (sc->irq_lost_tag != NULL)
		EVENTHANDLER_DEREGISTER(adln_gt911_lost, sc->irq_lost_tag);
	taskqueue_cancel_timeout(taskqueue_thread, &sc->poll, NULL);
	taskqueue_drain_timeout(taskqueue_thread, &sc->poll);
	evdev_free(sc->evdev);
	mtx_destroy(&sc->lock);
	return (0);
}

static int
gt911_suspend(device_t dev)
{
	struct gt911_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->lock);
	sc->suspended = true;
	sc->irq_mode = false;
	mtx_unlock(&sc->lock);
	taskqueue_cancel_timeout(taskqueue_thread, &sc->poll, NULL);
	taskqueue_drain_timeout(taskqueue_thread, &sc->poll);
	/* An empty frame releases any contacts carried across suspend. */
	evdev_sync(sc->evdev);
	return (0);
}

static int
gt911_resume(device_t dev)
{
	struct gt911_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->lock);
	sc->suspended = false;
	mtx_unlock(&sc->lock);
	if (sc->irq_tag != NULL && sc->irq_lost_tag != NULL)
		gt911_irq_ready(sc, sc->irq_source);
	mtx_lock(&sc->lock);
	if (!sc->irq_mode)
		taskqueue_enqueue_timeout(taskqueue_thread, &sc->poll, 1);
	mtx_unlock(&sc->lock);
	return (0);
}

static device_method_t gt911_methods[] = {
	DEVMETHOD(device_probe,		gt911_probe),
	DEVMETHOD(device_attach,	gt911_attach),
	DEVMETHOD(device_detach,	gt911_detach),
	DEVMETHOD(device_suspend,	gt911_suspend),
	DEVMETHOD(device_resume,	gt911_resume),
	DEVMETHOD_END
};

static driver_t gt911_driver = {
	"gt911",
	gt911_methods,
	sizeof(struct gt911_softc),
};

DRIVER_MODULE(gt911, iicbus, gt911_driver, 0, 0);
MODULE_DEPEND(gt911, acpi, 1, 1, 1);
MODULE_DEPEND(gt911, evdev, 1, 1, 1);
MODULE_DEPEND(gt911, iicbus, 1, 1, 1);
MODULE_VERSION(gt911, 1);
