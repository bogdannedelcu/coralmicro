/*
 * Copyright 2022 Google LLC
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "libs/tpu/usb_host_edgetpu.h"
#include <string.h>
#include "libs/nxp/rt1176-sdk/usb_host_config.h"
#include "third_party/nxp/rt1176-sdk/middleware/usb/host/usb_host.h"

/* Currently attached EdgeTPU class instance (protected by OSA critical
 * section).  Used by USB_HostEdgeTpuTryAcquire/Release to prevent detach
 * use-after-free when UsbHostTask tears down a detached device (C-18). */
static usb_host_edgetpu_instance_t *s_active_tpu_instance = NULL;

usb_host_edgetpu_instance_t *USB_HostEdgeTpuTryAcquire(
    usb_host_edgetpu_instance_t *inst)
{
    OSA_SR_ALLOC();
    usb_host_edgetpu_instance_t *acquired = NULL;
    OSA_ENTER_CRITICAL();
    if (inst != NULL && inst == s_active_tpu_instance && !inst->detached)
    {
        inst->refcount++;
        acquired = inst;
    }
    OSA_EXIT_CRITICAL();
    return acquired;
}

void USB_HostEdgeTpuRelease(usb_host_edgetpu_instance_t *inst)
{
    if (inst == NULL)
    {
        return;
    }
    OSA_SR_ALLOC();
    int32_t remaining;
    OSA_ENTER_CRITICAL();
    remaining = --inst->refcount;
    OSA_EXIT_CRITICAL();
    if (remaining == 0)
    {
        OSA_MemoryFree(inst);
    }
}

static usb_status_t USB_HostEdgeTpuOpenInterface(usb_host_edgetpu_instance_t *tpuInstance);
static usb_status_t USB_HostEdgeTpuOpenDataInterface(usb_host_edgetpu_instance_t *tpuInstance);

/* ============================================================
 * Per-transfer async callback plumbing.
 *
 * The legacy USB_HostEdgeTpuBulkOutSend/BulkInRecv APIs stash the
 * user's {callbackFn, callbackParam} on the *pipe* struct.  That
 * allows exactly one in-flight URB per pipe — a second submission
 * before completion overwrites the first's routing and the earlier
 * callback's `data`/`status` end up delivered to the later caller.
 *
 * The Async variants below put the user callback + param onto the
 * *transfer* itself via a small fixed-size pool of contexts.  Each
 * outstanding URB has its own slot, so we can queue multiple
 * transfers on the same EHCI pipe and let the schedule run them
 * back-to-back without host-side arbitration between IOCs.
 *
 * Pool sized to 8 matches USB_HOST_CONFIG_EHCI_MAX_QTD; in practice
 * we never want more than 2–3 outstanding on the bulk pipe.
 * ============================================================ */
#define USB_EDGETPU_ASYNC_CTX_POOL_SIZE 8

typedef struct {
    transfer_callback_t  user_cb;
    void                *user_param;
    usb_host_handle      hostHandle;
    volatile int         in_use;
} edgetpu_async_ctx_t;

static edgetpu_async_ctx_t s_async_ctx_pool[USB_EDGETPU_ASYNC_CTX_POOL_SIZE];

static edgetpu_async_ctx_t *EdgeTpuAllocAsyncCtx(void)
{
    for (int i = 0; i < USB_EDGETPU_ASYNC_CTX_POOL_SIZE; i++) {
        if (__sync_bool_compare_and_swap(&s_async_ctx_pool[i].in_use, 0, 1)) {
            return &s_async_ctx_pool[i];
        }
    }
    return NULL;
}

static void EdgeTpuFreeAsyncCtx(edgetpu_async_ctx_t *ctx)
{
    __atomic_store_n(&ctx->in_use, 0, __ATOMIC_RELEASE);
}

/* Per-transfer async debug counters — measure async path health. */
extern volatile uint32_t g_edgetpu_async_submit_ok;
extern volatile uint32_t g_edgetpu_async_submit_fail;
extern volatile uint32_t g_edgetpu_async_cb_fired;
extern volatile uint32_t g_edgetpu_async_cb_ok;
extern volatile uint32_t g_edgetpu_async_cb_fail;
volatile uint32_t g_edgetpu_async_submit_ok   = 0;
volatile uint32_t g_edgetpu_async_submit_fail = 0;
volatile uint32_t g_edgetpu_async_cb_fired    = 0;
volatile uint32_t g_edgetpu_async_cb_ok       = 0;
volatile uint32_t g_edgetpu_async_cb_fail     = 0;

/* NXP-stack-signature completion callback.  Pulls {user_cb,
 * user_param} off the transfer's private ctx, fires the user call,
 * then releases both the USB transfer and the ctx.  Runs in USB
 * host task context like every other transfer->callbackFn. */
static void EdgeTpuPerXferDispatch(void *param,
                                   usb_host_transfer_t *transfer,
                                   usb_status_t status)
{
    g_edgetpu_async_cb_fired++;
    if (status == kStatus_USB_Success) g_edgetpu_async_cb_ok++;
    else                               g_edgetpu_async_cb_fail++;
    edgetpu_async_ctx_t *ctx = (edgetpu_async_ctx_t *)param;
    if (ctx && ctx->user_cb) {
        ctx->user_cb(ctx->user_param, transfer->transferBuffer,
                     transfer->transferSofar, status);
    }
    USB_HostFreeTransfer(ctx ? ctx->hostHandle : NULL, transfer);
    if (ctx) EdgeTpuFreeAsyncCtx(ctx);
}


void USB_HostEdgeTpuSetInterfaceCallback(void *param, usb_host_transfer_t *transfer, usb_status_t status)
{
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t*)param;
    tpuInstance->controlTransfer = NULL;
    if (status == kStatus_USB_Success) {
        status = USB_HostEdgeTpuOpenInterface(tpuInstance);
    }

    if (tpuInstance->controlCallbackFn != NULL)
    {
        tpuInstance->controlCallbackFn(tpuInstance->controlCallbackParam, NULL, 0, status);
    }
    USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
}

usb_status_t USB_HostEdgeTpuInit(usb_device_handle deviceHandle, usb_host_class_handle *classHandle)
{
    uint32_t infoValue;
    /* malloc edgetpu class instance */
    usb_host_edgetpu_instance_t *tpuInstance =
        (usb_host_edgetpu_instance_t *)OSA_MemoryAllocate(sizeof(usb_host_edgetpu_instance_t));
    if (tpuInstance == NULL)
    {
        return kStatus_USB_AllocFail;
    }

    /* initialize tpu instance */
    memset(tpuInstance, 0, sizeof(*tpuInstance));
    tpuInstance->deviceHandle = deviceHandle;
    tpuInstance->interfaceHandle = NULL;
    tpuInstance->controlTransferStatus = USB_EDGETPU_TRANSFER_READY;
    tpuInstance->detached = 0U;
    tpuInstance->refcount = 1;
    USB_HostHelperGetPeripheralInformation(deviceHandle, kUSB_HostGetHostHandle, &infoValue);
    tpuInstance->hostHandle = (usb_host_handle)infoValue;
    USB_HostHelperGetPeripheralInformation(deviceHandle, kUSB_HostGetDeviceControlPipe, &infoValue);
    tpuInstance->controlPipe = (usb_host_pipe_handle)infoValue;
    {
        OSA_SR_ALLOC();
        OSA_ENTER_CRITICAL();
        s_active_tpu_instance = tpuInstance;
        OSA_EXIT_CRITICAL();
    }
    *classHandle = tpuInstance;
    return kStatus_USB_Success;
}

usb_status_t USB_HostEdgeTpuDeinit(usb_device_handle deviceHandle, usb_host_class_handle classHandle)
{
    usb_status_t status = kStatus_USB_Success;
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t *)classHandle;

    if (deviceHandle == NULL)
    {
        return kStatus_USB_InvalidHandle;
    }

    if (classHandle != NULL)
    {
        /* C-18: Stop any new submitters from acquiring tpuInstance before
         * cancelling transfers and closing pipes. */
        {
            OSA_SR_ALLOC();
            OSA_ENTER_CRITICAL();
            tpuInstance->detached = 1U;
            if (s_active_tpu_instance == tpuInstance)
            {
                s_active_tpu_instance = NULL;
            }
            OSA_EXIT_CRITICAL();
        }

        /* Allow any preempted lower-priority task to exit its brief
         * USB_HostSend/Recv/SendSetup call (typically < 50 us) before
         * closing pipes.  Bounded to 20 ms so UsbHostTask cannot stall. */
        for (int wait_ms = 0; wait_ms < 20; ++wait_ms)
        {
            OSA_SR_ALLOC();
            int32_t rc;
            OSA_ENTER_CRITICAL();
            rc = tpuInstance->refcount;
            OSA_EXIT_CRITICAL();
            if (rc <= 1)
            {
                break;
            }
            OSA_TimeDelay(1U);
        }

        for (int i = 0; i < USB_EDGETPU_ENDPOINT_NUM; i++)
        {
            if (tpuInstance->pipes[i].pipeHandle != NULL)
            {
                status = USB_HostCancelTransfer(tpuInstance->hostHandle, tpuInstance->pipes[i].pipeHandle, NULL);
                status = USB_HostClosePipe(tpuInstance->hostHandle, tpuInstance->pipes[i].pipeHandle);
                if (status != kStatus_USB_Success)
                {
                    usb_echo("Error when closing pipe\r\n");
                }
                tpuInstance->pipes[i].pipeHandle = NULL;
                tpuInstance->pipes[i].activeTransfer = NULL;
                tpuInstance->pipes[i].connected = false;
            }
        }

        if ((tpuInstance->controlPipe != NULL) && (tpuInstance->controlTransfer != NULL))
        {
            usb_host_transfer_t *ctrlXfer = tpuInstance->controlTransfer;
            tpuInstance->controlTransfer = NULL;
            tpuInstance->controlTransferStatus = USB_EDGETPU_TRANSFER_READY;
            status = USB_HostCancelTransfer(tpuInstance->hostHandle, tpuInstance->controlPipe, ctrlXfer);
        }
        USB_HostCloseDeviceInterface(deviceHandle, tpuInstance->interfaceHandle);
        /* Drop host owner's reference; frees immediately when refcount hits 0,
         * or defers to the last USB_HostEdgeTpuRelease() if one is still active. */
        USB_HostEdgeTpuRelease(tpuInstance);
    }
    else
    {
        USB_HostCloseDeviceInterface(deviceHandle, NULL);
    }
    return status;
}

usb_status_t USB_HostEdgeTpuGetStatus(usb_host_class_handle classHandle,
                                  uint8_t *statusData,
                                  transfer_callback_t callbackFn,
                                  void *callbackParam)
{
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t *)classHandle;
    if (tpuInstance == NULL) {
        return kStatus_USB_Error;
    }
    for (int i = 0; i < USB_EDGETPU_ENDPOINT_NUM; i++)
    {
        if (tpuInstance->pipes[i].connected == false && i != USB_EDGETPU_INTERRRUPT_ENDPOINT_INDEX) {
            return kStatus_USB_Error;
        }
    }
    return kStatus_USB_Success;
}

usb_status_t USB_HostEdgeTpuDetach(usb_host_class_handle classHandle,
                               uint16_t timeout,
                               transfer_callback_t callbackFn,
                               void *callbackParam)
{
    return kStatus_USB_Success;
}

static usb_status_t USB_HostEdgeTpuOpenInterface(usb_host_edgetpu_instance_t *tpuInstance)
{
    return USB_HostEdgeTpuOpenDataInterface(tpuInstance);
}

usb_status_t USB_HostEdgeTpuSetInterface(usb_host_class_handle classHandle,
                                     usb_host_interface_handle interfaceHandle,
                                     uint8_t alternateSetting,
                                     transfer_callback_t callbackFn,
                                     void *callbackParam)
{
    usb_status_t status;
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t *)classHandle;
    usb_host_transfer_t *transfer;
    uint8_t ep_index = 0;

    if (classHandle == NULL)
    {
        return kStatus_USB_InvalidHandle;
    }

    tpuInstance->interfaceHandle = interfaceHandle;

    status = USB_HostOpenDeviceInterface(tpuInstance->deviceHandle, interfaceHandle);
    if (status != kStatus_USB_Success)
    {
        return status;
    }
    for (ep_index = 0; ep_index < USB_EDGETPU_ENDPOINT_NUM; ++ep_index) {
        USB_HostCancelTransfer(tpuInstance->hostHandle, tpuInstance->pipes[ep_index].pipeHandle, NULL);
    }


    if (alternateSetting == 0 )
    {
        if (callbackFn != NULL)
        {
            status = USB_HostEdgeTpuOpenInterface(tpuInstance);
            callbackFn(callbackParam, NULL, 0, status);
        }
    }
    else
    {
        if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success)
        {
            return kStatus_USB_Error;
        }
        tpuInstance->controlCallbackFn = callbackFn;
        tpuInstance->controlCallbackParam = callbackParam;
        transfer->callbackFn = USB_HostEdgeTpuSetInterfaceCallback;
        transfer->callbackParam = tpuInstance;
        transfer->setupPacket->bRequest = USB_REQUEST_STANDARD_SET_INTERFACE;
        transfer->setupPacket->bmRequestType = USB_REQUEST_TYPE_RECIPIENT_INTERFACE;
        transfer->setupPacket->wIndex = USB_SHORT_TO_LITTLE_ENDIAN(
            ((usb_host_interface_t *)tpuInstance->interfaceHandle)->interfaceDesc->bInterfaceNumber);
        transfer->setupPacket->wValue  = USB_SHORT_TO_LITTLE_ENDIAN(alternateSetting);
        transfer->setupPacket->wLength = 0;
        transfer->transferBuffer = NULL;
        transfer->transferLength = 0;
        status = USB_HostSendSetup(tpuInstance->hostHandle, tpuInstance->controlPipe, transfer);

        if (status == kStatus_USB_Success)
        {
            tpuInstance->controlTransfer = transfer;
        }
        else
        {
            USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        }
    }
    return status;
}



static usb_status_t USB_HostEdgeTpuOpenDataInterface(usb_host_edgetpu_instance_t *tpuInstance)
{
    usb_status_t status;
    uint8_t ep_index = 0;
    usb_host_pipe_init_t pipeInit;
    usb_descriptor_endpoint_t *ep_desc = NULL;
    usb_host_interface_t *interfaceHandle;

    for (ep_index = 0; ep_index < USB_EDGETPU_ENDPOINT_NUM; ++ep_index) {
        if (tpuInstance->pipes[ep_index].pipeHandle != NULL) {
            status = USB_HostClosePipe(tpuInstance->hostHandle, tpuInstance->pipes[ep_index].pipeHandle);
            tpuInstance->pipes[ep_index].connected = false;
        }
    }

    status = USB_HostOpenDeviceInterface(tpuInstance->deviceHandle, tpuInstance->interfaceHandle);
    if (status != kStatus_USB_Success)
    {
        return status;
    }
    /* open interface pipes */
    interfaceHandle = (usb_host_interface_t *)tpuInstance->interfaceHandle;

    /* sentai: relaxed from `!= 6` to `< 3 || > ENDPOINT_NUM` so the
     * multi_ep variant (more endpoints) still enumerates while keeping a
     * defensive upper bound so the `pipes[]` array cannot be overrun. */
    if ((interfaceHandle->epCount) < USB_EDGETPU_MIN_ENDPOINTS ||
        (interfaceHandle->epCount) > USB_EDGETPU_ENDPOINT_NUM) {
        return kStatus_USB_Error;
    }

    /* sentai: snapshot the endpoint descriptor list into a task-readable
     * global so user code (or a post-boot diagnostic) can see exactly what
     * the firmware variant exposed.  This is especially important for the
     * multi_ep variant, which advertises more bulk endpoints than the
     * 6-endpoint single_ep default.  Recorded BEFORE we touch the pipes
     * array so the snapshot reflects device reality, not host allocation. */
    extern void sentai_usb_edgetpu_record_ep(uint8_t addr, uint8_t attrs,
                                             uint16_t maxp, uint8_t interval);
    extern void sentai_usb_edgetpu_begin_enum(uint8_t total);
    sentai_usb_edgetpu_begin_enum(interfaceHandle->epCount);
    for (int probe = 0; probe < interfaceHandle->epCount; ++probe) {
        usb_descriptor_endpoint_t *d = interfaceHandle->epList[probe].epDesc;
        sentai_usb_edgetpu_record_ep(
            d->bEndpointAddress, d->bmAttributes,
            USB_SHORT_FROM_LITTLE_ENDIAN_ADDRESS(d->wMaxPacketSize),
            d->bInterval);
    }

    for (ep_index = 0; ep_index < interfaceHandle->epCount; ++ep_index)
    {
        ep_desc = interfaceHandle->epList[ep_index].epDesc;
        if (((ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_MASK) ==
             USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_IN) &&
            ((ep_desc->bmAttributes & USB_DESCRIPTOR_ENDPOINT_ATTRIBUTE_TYPE_MASK) == USB_ENDPOINT_BULK))
        {
            pipeInit.devInstance = tpuInstance->deviceHandle;
            pipeInit.pipeType = USB_ENDPOINT_BULK;
            pipeInit.direction = USB_IN;
            pipeInit.endpointAddress = (ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_NUMBER_MASK);
            pipeInit.interval = ep_desc->bInterval;
            pipeInit.maxPacketSize = USB_EDGETPU_BULK_IN_PACKET_SIZE;
            pipeInit.numberPerUframe = (USB_SHORT_FROM_LITTLE_ENDIAN_ADDRESS(ep_desc->wMaxPacketSize) &
                                        USB_DESCRIPTOR_ENDPOINT_MAXPACKETSIZE_MULT_TRANSACTIONS_MASK);
            pipeInit.nakCount = USB_HOST_CONFIG_MAX_NAK;

            tpuInstance->pipes[ep_index].packetSize = pipeInit.maxPacketSize;
            tpuInstance->pipes[ep_index].pipeType = USB_ENDPOINT_BULK;
            tpuInstance->pipes[ep_index].endPoint = pipeInit.endpointAddress;
            tpuInstance->pipes[ep_index].direction = USB_IN;
            tpuInstance->pipes[ep_index].connected = true;

            status = USB_HostOpenPipe(tpuInstance->hostHandle, &tpuInstance->pipes[ep_index].pipeHandle, &pipeInit);
            if (status != kStatus_USB_Success)
            {
                tpuInstance->pipes[ep_index].connected = false;
                return kStatus_USB_Error;
            }
        }
        else if (((ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_MASK) ==
                  USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_OUT) &&
                 ((ep_desc->bmAttributes & USB_DESCRIPTOR_ENDPOINT_ATTRIBUTE_TYPE_MASK) == USB_ENDPOINT_BULK))
        {
            pipeInit.devInstance = tpuInstance->deviceHandle;
            pipeInit.pipeType = USB_ENDPOINT_BULK;
            pipeInit.direction = USB_OUT;
            pipeInit.endpointAddress = (ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_NUMBER_MASK);
            pipeInit.interval = ep_desc->bInterval;
            pipeInit.maxPacketSize = USB_EDGETPU_BULK_OUT_PACKET_SIZE; // Limited by the EdgeTpu HW.
            pipeInit.numberPerUframe = (USB_SHORT_FROM_LITTLE_ENDIAN_ADDRESS(ep_desc->wMaxPacketSize) &
                                        USB_DESCRIPTOR_ENDPOINT_MAXPACKETSIZE_MULT_TRANSACTIONS_MASK);
            pipeInit.nakCount = USB_HOST_CONFIG_MAX_NAK;

            tpuInstance->pipes[ep_index].packetSize = pipeInit.maxPacketSize;
            tpuInstance->pipes[ep_index].pipeType = USB_ENDPOINT_BULK;
            tpuInstance->pipes[ep_index].endPoint = pipeInit.endpointAddress;
            tpuInstance->pipes[ep_index].direction = USB_OUT;
            tpuInstance->pipes[ep_index].connected = true;

            status = USB_HostOpenPipe(tpuInstance->hostHandle, &tpuInstance->pipes[ep_index].pipeHandle, &pipeInit);
            if (status != kStatus_USB_Success)
            {
                tpuInstance->pipes[ep_index].connected = false;
                return kStatus_USB_Error;
            }
        }
         else if (((ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_MASK) ==
                  USB_DESCRIPTOR_ENDPOINT_ADDRESS_DIRECTION_IN) &&
                 ((ep_desc->bmAttributes & USB_DESCRIPTOR_ENDPOINT_ATTRIBUTE_TYPE_MASK) == USB_ENDPOINT_INTERRUPT))
        {
            pipeInit.devInstance = tpuInstance->deviceHandle;
            pipeInit.pipeType = USB_ENDPOINT_INTERRUPT;
            pipeInit.direction = USB_IN;
            pipeInit.endpointAddress = (ep_desc->bEndpointAddress & USB_DESCRIPTOR_ENDPOINT_ADDRESS_NUMBER_MASK);
            pipeInit.interval = ep_desc->bInterval;
            pipeInit.maxPacketSize = (uint16_t)(USB_SHORT_FROM_LITTLE_ENDIAN_ADDRESS(ep_desc->wMaxPacketSize) &
                                                USB_DESCRIPTOR_ENDPOINT_MAXPACKETSIZE_SIZE_MASK);
            pipeInit.numberPerUframe = (USB_SHORT_FROM_LITTLE_ENDIAN_ADDRESS(ep_desc->wMaxPacketSize) &
                                        USB_DESCRIPTOR_ENDPOINT_MAXPACKETSIZE_MULT_TRANSACTIONS_MASK);
            pipeInit.nakCount = USB_HOST_CONFIG_MAX_NAK;

            tpuInstance->pipes[ep_index].packetSize = pipeInit.maxPacketSize;
            tpuInstance->pipes[ep_index].pipeType = USB_ENDPOINT_INTERRUPT;
            tpuInstance->pipes[ep_index].endPoint = pipeInit.endpointAddress;
            tpuInstance->pipes[ep_index].direction = USB_IN;
            tpuInstance->pipes[ep_index].connected = true;

            status = USB_HostOpenPipe(tpuInstance->hostHandle, &tpuInstance->pipes[ep_index].pipeHandle, &pipeInit);
            if (status != kStatus_USB_Success)
            {
                tpuInstance->pipes[ep_index].connected = false;
                // TODO(henryherman) Failing to open the interrupt endpoint due to bandwidth check.
                //return kStatus_USB_Error;
                continue;
            }
        }
        else
        {
        }
    }
    return kStatus_USB_Success;
}


static int8_t USB_HostEdgeTpuGetPipeIndexFromEndpoint(usb_host_edgetpu_instance_t *tpuInstance,
                                                      uint8_t endPoint,
                                                      uint8_t direction)
{
    for (int i = 0; i < USB_EDGETPU_ENDPOINT_NUM; i++)
    {
        if (tpuInstance->pipes[i].endPoint == endPoint &&
            tpuInstance->pipes[i].direction == direction) {
            return i;
        }
    }
    return -1;
}


extern volatile uint32_t g_edgetpu_legacy_cb_entered;
extern volatile uint32_t g_edgetpu_legacy_cb_found_pipe;
extern volatile uint32_t g_edgetpu_legacy_cb_called_user;
extern volatile uint32_t g_edgetpu_legacy_cb_no_pipe;
volatile uint32_t g_edgetpu_legacy_cb_entered    = 0;
volatile uint32_t g_edgetpu_legacy_cb_found_pipe = 0;
volatile uint32_t g_edgetpu_legacy_cb_called_user= 0;
volatile uint32_t g_edgetpu_legacy_cb_no_pipe    = 0;

static void USB_HostEdgeTpuPipeCallback(void *param,
                                           usb_host_transfer_t *transfer,
                                           usb_status_t status)
{
    g_edgetpu_legacy_cb_entered++;
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t *)param;
    int8_t index = -1;
    for (int i = 0; i < USB_EDGETPU_ENDPOINT_NUM; i++)
    {
        if (tpuInstance->pipes[i].activeTransfer == transfer) {
            index = i;
            break;
        }
    }
    if (!(index < 0)) {
        g_edgetpu_legacy_cb_found_pipe++;
        usb_host_edgetpu_pipe_t *edgeTpuPipe = &tpuInstance->pipes[index];
        if (edgeTpuPipe->callbackFn != NULL) {
            g_edgetpu_legacy_cb_called_user++;
            edgeTpuPipe->callbackFn(edgeTpuPipe->callbackParam, transfer->transferBuffer, transfer->transferSofar, status);
        }
        edgeTpuPipe->activeTransfer = NULL;
        edgeTpuPipe->transferStatus = USB_EDGETPU_TRANSFER_READY;
    } else {
        g_edgetpu_legacy_cb_no_pipe++;
    }
    USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
}


extern volatile uint32_t g_edgetpu_bo_fail_pipe_idx;
extern volatile uint32_t g_edgetpu_bo_fail_not_bulk;
extern volatile uint32_t g_edgetpu_bo_fail_malloc;
extern volatile uint32_t g_edgetpu_bo_fail_send;
extern volatile uint32_t g_edgetpu_bo_ok;
volatile uint32_t g_edgetpu_bo_fail_pipe_idx = 0;
volatile uint32_t g_edgetpu_bo_fail_not_bulk = 0;
volatile uint32_t g_edgetpu_bo_fail_malloc   = 0;
volatile uint32_t g_edgetpu_bo_fail_send     = 0;
volatile uint32_t g_edgetpu_bo_ok            = 0;

usb_status_t USB_HostEdgeTpuBulkOutSend(usb_host_edgetpu_instance_t *tpuInstance,
                                            uint8_t endPoint,
                                            uint8_t* buffer,
                                            uint32_t length,
                                            transfer_callback_t callbackFn,
                                            void *callbackParam)
{
    usb_host_transfer_t *transfer;

    if (tpuInstance == NULL || tpuInstance->detached)
    {
        return kStatus_USB_InvalidHandle;
    }

    // Determine index of pipe to endpoint
    int8_t index = USB_HostEdgeTpuGetPipeIndexFromEndpoint(tpuInstance, endPoint, USB_OUT);
    if (index < 0)
    {
        g_edgetpu_bo_fail_pipe_idx++;
        return kStatus_USB_InvalidParameter;
    }
    usb_host_edgetpu_pipe_t *pipe = &tpuInstance->pipes[index];

    // Check endpoint is BULK
    if (pipe->pipeType != USB_ENDPOINT_BULK)
    {
        g_edgetpu_bo_fail_not_bulk++;
        return kStatus_USB_InvalidParameter;
    }

    if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success)
    {
        g_edgetpu_bo_fail_malloc++;
        return kStatus_USB_Error;
    }

    transfer->transferBuffer = buffer;
    transfer->transferLength = length;
    transfer->callbackFn = USB_HostEdgeTpuPipeCallback;
    transfer->callbackParam = tpuInstance;
    transfer->direction = USB_OUT;
    pipe->transferStatus = USB_EDGETPU_TRANSFER_BUSY;
    pipe->callbackFn = callbackFn;
    pipe->callbackParam = callbackParam;
    pipe->activeTransfer = transfer;

    if (USB_HostSend(tpuInstance->hostHandle, pipe->pipeHandle, transfer) != kStatus_USB_Success)
    {
        g_edgetpu_bo_fail_send++;
        pipe->transferStatus = USB_EDGETPU_TRANSFER_READY;
        pipe->activeTransfer = NULL;
        USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        return kStatus_USB_Error;
    }
    g_edgetpu_bo_ok++;
    return kStatus_USB_Success;
}


/* NASA/JPL: On sema timeout in the TPU driver we need to unhook the
 * in-flight transfer from the EHCI async schedule — otherwise a
 * subsequent submit overwrites pipe->activeTransfer and the orphan
 * callback, when it finally fires, can't match a pipe (cb_nopipe)
 * and is routed to cleanup only, never signaling the waiting sema.
 * That cascades every subsequent invoke into 2 s timeouts.
 *
 * USB_HostCancelTransfer is async: it queues a cancel and returns
 * Success.  The EHCI driver eventually calls transfer->callbackFn
 * with kStatus_USB_TransferCancel, which flows through our
 * USB_HostEdgeTpuPipeCallback -> user lambda.  The caller is
 * expected to wait on their sema again after calling this helper
 * so the stack-allocated UsbTransferMetadata remains alive until
 * the cancel callback lands (otherwise the lambda dereferences a
 * dead stack frame).
 *
 * Returns kStatus_USB_Success if a cancel was issued or no
 * transfer was in-flight (idempotent).  Errors only on invalid
 * endpoint or pipe not open.
 */
usb_status_t USB_HostEdgeTpuCancelInFlight(usb_host_edgetpu_instance_t *tpuInstance,
                                             uint8_t endPoint,
                                             uint8_t direction)
{
    if (tpuInstance == NULL || tpuInstance->detached) return kStatus_USB_InvalidHandle;
    int8_t index = USB_HostEdgeTpuGetPipeIndexFromEndpoint(tpuInstance, endPoint, direction);
    if (index < 0) return kStatus_USB_InvalidParameter;
    usb_host_edgetpu_pipe_t *pipe = &tpuInstance->pipes[index];
    if (pipe->pipeHandle == NULL) return kStatus_USB_InvalidHandle;
    usb_host_transfer_t *xfer = pipe->activeTransfer;
    if (xfer == NULL) return kStatus_USB_Success;   // nothing to cancel
    return USB_HostCancelTransfer(tpuInstance->hostHandle, pipe->pipeHandle, xfer);
}

usb_status_t USB_HostEdgeTpuBulkOutSendAsync(usb_host_edgetpu_instance_t *tpuInstance,
                                             uint8_t endPoint,
                                             uint8_t* buffer,
                                             uint32_t length,
                                             transfer_callback_t callbackFn,
                                             void *callbackParam)
{
    usb_host_transfer_t *transfer;
    if (tpuInstance == NULL || tpuInstance->detached) return kStatus_USB_InvalidHandle;
    int8_t index = USB_HostEdgeTpuGetPipeIndexFromEndpoint(tpuInstance, endPoint, USB_OUT);
    if (index < 0) return kStatus_USB_InvalidParameter;
    usb_host_edgetpu_pipe_t *pipe = &tpuInstance->pipes[index];
    if (pipe->pipeType != USB_ENDPOINT_BULK) return kStatus_USB_InvalidParameter;

    edgetpu_async_ctx_t *ctx = EdgeTpuAllocAsyncCtx();
    if (!ctx) return kStatus_USB_Error;
    ctx->user_cb    = callbackFn;
    ctx->user_param = callbackParam;
    ctx->hostHandle = tpuInstance->hostHandle;

    if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success) {
        EdgeTpuFreeAsyncCtx(ctx);
        return kStatus_USB_Error;
    }
    transfer->transferBuffer = buffer;
    transfer->transferLength = length;
    transfer->callbackFn     = EdgeTpuPerXferDispatch;
    transfer->callbackParam  = ctx;
    transfer->direction      = USB_OUT;

    if (USB_HostSend(tpuInstance->hostHandle, pipe->pipeHandle, transfer) != kStatus_USB_Success) {
        g_edgetpu_async_submit_fail++;
        USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        EdgeTpuFreeAsyncCtx(ctx);
        return kStatus_USB_Error;
    }
    g_edgetpu_async_submit_ok++;
    return kStatus_USB_Success;
}

usb_status_t USB_HostEdgeTpuBulkInRecvAsync(usb_host_edgetpu_instance_t *tpuInstance,
                                            uint8_t endPoint,
                                            uint8_t *buffer,
                                            uint32_t length,
                                            transfer_callback_t callbackFn,
                                            void *callbackParam)
{
    usb_host_transfer_t *transfer;
    if (tpuInstance == NULL || tpuInstance->detached) return kStatus_USB_InvalidHandle;
    int8_t index = USB_HostEdgeTpuGetPipeIndexFromEndpoint(tpuInstance, endPoint, USB_IN);
    if (index < 0) return kStatus_USB_InvalidParameter;
    usb_host_edgetpu_pipe_t *pipe = &tpuInstance->pipes[index];
    if (pipe->pipeType != USB_ENDPOINT_BULK) return kStatus_USB_InvalidParameter;

    edgetpu_async_ctx_t *ctx = EdgeTpuAllocAsyncCtx();
    if (!ctx) return kStatus_USB_Error;
    ctx->user_cb    = callbackFn;
    ctx->user_param = callbackParam;
    ctx->hostHandle = tpuInstance->hostHandle;

    if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success) {
        EdgeTpuFreeAsyncCtx(ctx);
        return kStatus_USB_Error;
    }
    transfer->transferBuffer = buffer;
    transfer->transferLength = length;
    transfer->callbackFn     = EdgeTpuPerXferDispatch;
    transfer->callbackParam  = ctx;
    transfer->direction      = USB_IN;

    if (USB_HostRecv(tpuInstance->hostHandle, pipe->pipeHandle, transfer) != kStatus_USB_Success) {
        USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        EdgeTpuFreeAsyncCtx(ctx);
        return kStatus_USB_Error;
    }
    return kStatus_USB_Success;
}

usb_status_t USB_HostEdgeTpuBulkInRecv(usb_host_edgetpu_instance_t *tpuInstance,
                                 uint8_t endPoint,
                                 uint8_t *buffer,
                                 uint32_t length,
                                 transfer_callback_t callbackFn,
                                 void *callbackParam)
{
    usb_host_transfer_t *transfer;

    if (tpuInstance == NULL || tpuInstance->detached)
    {
        return kStatus_USB_InvalidHandle;
    }

    // Determine index of pipe from endpoint
    int8_t index = USB_HostEdgeTpuGetPipeIndexFromEndpoint(tpuInstance, endPoint, USB_IN);
    if (index < 0)
    {
        return kStatus_USB_InvalidParameter;
    }
    usb_host_edgetpu_pipe_t *pipe = &tpuInstance->pipes[index];

    // Check endpoint is BULK
    if (pipe->pipeType != USB_ENDPOINT_BULK)
    {
        return kStatus_USB_InvalidParameter;
    }

    // Allocate memory for transfer
    if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success)
    {
        return kStatus_USB_Error;
    }

    pipe->callbackFn = callbackFn;
    pipe->callbackParam = callbackParam;
    pipe->activeTransfer = transfer;
    pipe->transferStatus = USB_EDGETPU_TRANSFER_BUSY;
    transfer->transferBuffer = buffer;
    transfer->transferLength = length;
    transfer->callbackFn = USB_HostEdgeTpuPipeCallback;
    transfer->callbackParam = tpuInstance;
    transfer->direction = USB_IN;

    if (USB_HostRecv(tpuInstance->hostHandle, pipe->pipeHandle, transfer) != kStatus_USB_Success)
    {
        pipe->transferStatus = USB_EDGETPU_TRANSFER_READY;
        pipe->activeTransfer = NULL;
        USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        return kStatus_USB_Error;
    }
    return kStatus_USB_Success;
}


static void USB_HostEdgeTpuControlPipeCallback(void *param, usb_host_transfer_t *transfer, usb_status_t status)
{
    usb_host_edgetpu_instance_t *tpuInstance = (usb_host_edgetpu_instance_t *)param;

    /* C-19: clear controlTransfer and mark READY before invoking callback /
     * freeing transfer so Deinit() never cancels a freed/reused handle. */
    if (tpuInstance->controlTransfer == transfer)
    {
        tpuInstance->controlTransfer = NULL;
    }
    tpuInstance->controlTransferStatus = USB_EDGETPU_TRANSFER_READY;
    if (tpuInstance->controlCallbackFn != NULL)
    {
        tpuInstance->controlCallbackFn(tpuInstance->controlCallbackParam, transfer->transferBuffer,
                                       transfer->transferSofar, status);
    }
    USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
}


usb_status_t USB_HostEdgeTpuControl(usb_host_edgetpu_instance_t *tpuInstance,
                                               usb_setup_struct_t *setupPacket,
                                               uint8_t* buffer,
                                               transfer_callback_t callbackFn,
                                               void *callbackParam)
{
    usb_host_transfer_t *transfer;
    if (tpuInstance == NULL || tpuInstance->detached)
    {
        return kStatus_USB_InvalidHandle;
    }
    if (USB_HostMallocTransfer(tpuInstance->hostHandle, &transfer) != kStatus_USB_Success)
    {
        return kStatus_USB_Error;
    }
    tpuInstance->controlCallbackFn = callbackFn;
    tpuInstance->controlCallbackParam = callbackParam;
    transfer->transferBuffer = buffer;
    transfer->transferLength = setupPacket->wLength;
    transfer->callbackFn = USB_HostEdgeTpuControlPipeCallback;
    transfer->callbackParam = tpuInstance;
    transfer->setupPacket->bRequest = setupPacket->bRequest;
    transfer->setupPacket->bmRequestType = setupPacket->bmRequestType;
    transfer->setupPacket->wValue = USB_SHORT_TO_LITTLE_ENDIAN(setupPacket->wValue);
    transfer->setupPacket->wIndex = USB_SHORT_TO_LITTLE_ENDIAN(setupPacket->wIndex);
    transfer->setupPacket->wLength = USB_SHORT_TO_LITTLE_ENDIAN(setupPacket->wLength);

    tpuInstance->controlTransfer = transfer;
    tpuInstance->controlTransferStatus = USB_EDGETPU_TRANSFER_BUSY;
    if (USB_HostSendSetup(tpuInstance->hostHandle,
                          tpuInstance->controlPipe, transfer) != kStatus_USB_Success)
    {
        tpuInstance->controlTransfer = NULL;
        tpuInstance->controlTransferStatus = USB_EDGETPU_TRANSFER_READY;
        USB_HostFreeTransfer(tpuInstance->hostHandle, transfer);
        return kStatus_USB_Error;
    }
    return kStatus_USB_Success;
}


