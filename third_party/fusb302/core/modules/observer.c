/*******************************************************************************
 * @file third_party/fusb302/core/modules/observer.c
 * @brief Bounded synchronous event dispatcher for the FUSB302 port engines.
 *
 * @details The Type-C and PD layers publish events to callbacks registered with a
 * mask and borrowed context. Notifications use a snapshot of the table.
 * A callback that adds or removes a subscription changes future dispatches.
 * remove_observer() removes all entries for the supplied handler.
 *
 * Use a single execution context for registration and polling. Keep
 * registered contexts valid throughout any in-progress dispatch.
 * @author   USB PD Firmware Team
 *
 * Copyright 2018 ON Semiconductor. All rights reserved.
 *
 * This software and/or documentation is licensed by ON Semiconductor under
 * limited terms and conditions. The terms and conditions pertaining to the
 * software and/or documentation are available at
 * http://www.onsemi.com/site/pdf/ONSEMI_T&C.pdf
 * ("ON Semiconductor Standard Terms and Conditions of Sale, Section 8 Software").
 *
 * DO NOT USE THIS SOFTWARE AND/OR DOCUMENTATION UNLESS YOU HAVE CAREFULLY
 * READ AND YOU AGREE TO THE LIMITED TERMS AND CONDITIONS. BY USING THIS
 * SOFTWARE AND/OR DOCUMENTATION, YOU AGREE TO THE LIMITED TERMS AND CONDITIONS.
 ******************************************************************************/
#include "observer.h"

/**
 * Private structure for manipulation list of observers
 */
typedef struct
{
	FSC_U32 event;
    EventHandler event_handler;
    void *context;
} Observer_t;

/**
 * Private list of registered observers. upto MAX_OBSERVERS
 */
typedef struct
{
	FSC_U8 obs_count;
    Observer_t list[MAX_OBSERVERS];
} ObserversList_t;

static ObserversList_t observers = {0}; ///< Subscriptions shared by the port polling context.

/*
 * Subscribe a callback with an event mask and a caller-owned context.
 * event — Nonzero mask of FUSB302 notifications subscribed to.
 * handler — Callback invoked once for each matching subscription.
 * context — Caller-owned pointer passed to the handler. Keep it valid through dispatch.
 * Result — TRUE if registered or FALSE for an invalid mask, null handler or full table.
 */
FSC_BOOL register_observer(FSC_U32 event, EventHandler handler, void *context)
{
    FSC_BOOL status = FALSE;
    if (event != 0 && handler != 0 && observers.obs_count < MAX_OBSERVERS)
    {
        observers.list[observers.obs_count].event = event;
        observers.list[observers.obs_count].event_handler = handler;
        observers.list[observers.obs_count].context = context;
        observers.obs_count++;
        status = TRUE;
    }
    return status;
}

/*
 * Remove every subscription registered with the callback.
 * handler — Callback whose subscriptions are all removed from future dispatches.
 */
void remove_observer(EventHandler handler)
{
    FSC_U8 kept = 0;
    for (FSC_U8 i = 0; i < observers.obs_count; ++i)
    {
        if (observers.list[i].event_handler != handler)
            observers.list[kept++] = observers.list[i];
    }
    /* A callback may be registered for several masks. Keep the compacted count. */
    observers.obs_count = kept;
}

/*
 * Dispatch a snapshot of matching subscriptions in registration order.
 * event — Mask of events reported by the core.
 * portId — Emitter's seven-bit FUSB302 address.
 * app_ctx — Optional per-event data passed through to handlers.
 * Uses a subscription snapshot. Registration changes made by a handler affect later
 * notifications.
 */
void notify_observers(FSC_U32 event, FSC_U8 portId, void *app_ctx)
{
    /* Callback registration changes apply to the next dispatch. */
    const ObserversList_t snapshot = observers;
    for (FSC_U8 i = 0; i < snapshot.obs_count; ++i)
    {
        const Observer_t *subscription = &snapshot.list[i];
        if (subscription->event & event)
            subscription->event_handler(event, portId, subscription->context, app_ctx);
    }
}
