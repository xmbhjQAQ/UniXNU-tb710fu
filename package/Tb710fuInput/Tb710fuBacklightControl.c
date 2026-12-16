// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <sys/param.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "Tb710fuBacklightControl.h"
#include "Tb710fuInput.h"

static int panel_brightness_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;

    int percent;
    if (req->oldptr) {
        const int error = tb710fu_backlight_panel_get(&percent);
        if (error) return error;
        const int copy_error = SYSCTL_OUT(req, &percent, sizeof(percent));
        if (copy_error) return copy_error;
    } else if (!req->newptr) {
        return SYSCTL_OUT(req, NULL, sizeof(percent));
    }

    if (!req->newptr) return 0;
    if (req->newlen != sizeof(percent)) return EINVAL;
    const int error = SYSCTL_IN(req, &percent, sizeof(percent));
    return error ? error : tb710fu_backlight_panel_set(percent);
}

/* The handler applies normal IOService console/root policy to writes. */
SYSCTL_PROC(_kern, OID_AUTO, tb710fu_brightness,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, panel_brightness_sysctl, "I", "TB710FU panel brightness in percent");

static int auto_brightness_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_backlight_auto_get_enabled();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    tb710fu_backlight_auto_enable(val != 0);
    return 0;
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_auto_brightness,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, auto_brightness_sysctl, "I", "TB710FU ambient-light auto-brightness enable (0/1)");

static int cover_closed_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_cover_is_closed();
    return SYSCTL_OUT(req, &val, sizeof(val));
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_cover_closed,
    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, cover_closed_sysctl, "I", "TB710FU flip-cover Hall sensor GPIO66 (1=closed 0=open -1=unmapped)");

static int torch_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_torch_get_ma();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    return tb710fu_torch_set_ma(val);
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_torch,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, torch_sysctl, "I", "TB710FU PM8550 rear torch LED current in mA (0=off, 1..200)");

static int double_tap_wake_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_double_tap_wake_get();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    tb710fu_double_tap_wake_set(val != 0);
    return 0;
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_double_tap_wake,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, double_tap_wake_sysctl, "I", "TB710FU double-tap-to-wake enable (0/1)");

static int pen_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_pen_get();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    tb710fu_pen_set(val != 0);
    return 0;
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_pen,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, pen_sysctl, "I", "TB710FU active stylus (Tab Pen Plus) enable (0/1)");

static int pogo_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_pogo_get();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    tb710fu_pogo_set(val != 0);
    return 0;
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_pogo,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, pogo_sysctl, "I", "TB710FU 3-pin Pogo keyboard/touchpad enable (0/1)");

static int pogo_attached_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_pogo_attached_get();
    return SYSCTL_OUT(req, &val, sizeof(val));
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_pogo_attached,
    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, pogo_attached_sysctl, "I", "TB710FU Pogo keyboard plug sensor GPIO81 (1=attached 0=detached -1=unmapped)");

static int touch_charger_sysctl SYSCTL_HANDLER_ARGS
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = tb710fu_touch_charger_get();
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    tb710fu_touch_charger_set(val);
    return 0;
}

SYSCTL_PROC(_kern, OID_AUTO, tb710fu_touch_charger,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, touch_charger_sysctl, "I", "TB710FU NT36532 charger noise-immunity mode (-1=auto, 0=off, 1=on)");
