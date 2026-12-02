/*******************************************************************************
 * @file third_party/fusb302/core/modules/observer.h
 * @brief Subscription API for synchronous FUSB302 port notifications.
 *
 * @details Register an event mask, handler and caller-owned context before servicing
 * the port. The callback receives the emitted mask, the controller I2C
 * address and optional event data. Subscription storage is bounded by
 * MAX_OBSERVERS. Contexts and event data are borrowed, and registrations
 * changed during a callback take effect on subsequent notifications.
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
#ifndef MODULES_OBSERVER_H_
#define MODULES_OBSERVER_H_

#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** if MAX_OBSERVERS are not defined either at compile time or in platform.h */
#ifndef MAX_OBSERVERS
#define MAX_OBSERVERS 10
#endif ///< MAX_OBSERVERS

    /**
     * @brief Receive a synchronous notification from the port polling context.
     * @param event Matching event mask.
     * @param portId Seven-bit FUSB302 address of the emitter.
     * @param usr_ctx Borrowed registration context.
     * @param app_ctx Optional data supplied for this particular event.
     */
    typedef void (*EventHandler)(FSC_U32 event, FSC_U8 portId, void* usr_ctx, void* app_ctx);

    /**
     * @brief Subscribe a callback to matching event bits.
     * @param event Nonzero mask of FUSB302 notifications subscribed to.
     * @param handler Callback invoked once for each matching subscription.
     * @param[in] context Caller-owned pointer passed to the handler. Keep it valid through
     *     dispatch.
     * @return TRUE if registered or FALSE for an invalid mask, null handler or full table.
     */
    FSC_BOOL register_observer(FSC_U32 event, EventHandler handler, void* context);

    /**
     * @brief Remove all subscriptions that use the specified handler.
     * @param handler Callback whose subscriptions are all removed from future dispatches.
     */
    void remove_observer(EventHandler handler);

    /**
     * @brief Dispatch the event to a snapshot of matching observers in registration order.
     * @param event Mask of events reported by the core.
     * @param portId Emitter's seven-bit FUSB302 address.
     * @param[in] app_ctx Optional per-event data passed through to handlers.
     * @details Uses a subscription snapshot. Registration changes made by a handler affect later
     * notifications.
     */
    void notify_observers(FSC_U32 event, FSC_U8 portId, void* app_ctx);

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* MODULES_OBSERVER_H_ */
