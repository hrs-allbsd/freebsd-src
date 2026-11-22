/*-
 * SPDX-License-Identifier: BSD-2-Clause
 */

#ifndef _DEV_GPIO_INTEL_GT911_GPIO_H_
#define _DEV_GPIO_INTEL_GT911_GPIO_H_

/* Experimental single-pin interface.  Notifications run in thread context. */
typedef void (*adln_gt911_query_fn)(void *, ACPI_HANDLE, bool *);
typedef void (*adln_gt911_notify_fn)(void *, ACPI_HANDLE);
EVENTHANDLER_DECLARE(adln_gt911_query, adln_gt911_query_fn);
EVENTHANDLER_DECLARE(adln_gt911_irq, adln_gt911_notify_fn);
EVENTHANDLER_DECLARE(adln_gt911_ready, adln_gt911_notify_fn);
EVENTHANDLER_DECLARE(adln_gt911_lost, adln_gt911_notify_fn);

#endif
