#include "bsp_usb_cdc.h"

#include <string.h>

int BspUsbCdc_init(BspUsbCdc_t *self, BspUsbCdcTxFn tx_fn, void *tx_context) {
    if (self == NULL) {
        return -1;
    }
    memset(self, 0, sizeof(*self));
    self->tx_fn = tx_fn;
    self->tx_context = tx_context;
    return 0;
}

int BspUsbCdc_bindRx(BspUsbCdc_t *self, BspUsbCdcRxFn rx_cb, void *rx_context) {
    if (self == NULL) {
        return -1;
    }
    self->rx_cb = rx_cb;
    self->rx_context = rx_context;
    return 0;
}

int BspUsbCdc_send(BspUsbCdc_t *self, const uint8_t *data, uint16_t len) {
    int result;

    if (self == NULL || self->tx_fn == NULL) {
        return -1;
    }
    if (len == 0u) {
        return 0;
    }
    if (data == NULL) {
        return -1;
    }
    if (len > BSP_USB_CDC_TX_MAX) {
        return -1;
    }
    if (self->tx_busy != 0u) {
        self->tx_busy_count++;
        return -2;
    }

    memcpy(self->tx_buf, data, len);
    result = self->tx_fn(self->tx_buf, len, self->tx_context);
    if (result == 0) {
        self->tx_busy = 1u;
        self->tx_count++;
    } else if (result == -2) {
        self->tx_busy_count++;
    } else {
        self->tx_fail++;
    }
    return result;
}

void BspUsbCdc_onRx(BspUsbCdc_t *self, const uint8_t *data, uint16_t len) {
    if (self == NULL || data == NULL || len == 0u) {
        return;
    }
    self->rx_count++;
    if (self->rx_cb != NULL) {
        self->rx_cb(data, len, self->rx_context);
    }
}

void BspUsbCdc_onTxCplt(BspUsbCdc_t *self) {
    if (self == NULL) {
        return;
    }
    self->tx_busy = 0u;
}

int BspUsbCdc_busy(const BspUsbCdc_t *self) {
    if (self == NULL) {
        return 0;
    }
    return self->tx_busy != 0u ? 1 : 0;
}
