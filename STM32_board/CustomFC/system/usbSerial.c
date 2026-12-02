#include "usbSerial.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define txQueueSize 2048u   // start-up text easily fits, so it isn't lost before the terminal opens
#define txChunkSize 256u    // most sent in one USB transfer

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t txQueue[txQueueSize];
static volatile uint16_t head = 0;   // written by usbSerialWrite (main code)
static volatile uint16_t tail = 0;   // moved by usbSerialKick (main code or USB interrupt)
static uint8_t txChunk[txChunkSize]; // must stay untouched until the transfer is done


int usbSerialWrite(const char *data, int len){

    if(data == NULL || len <= 0) return 0;

    for(int i = 0; i < len; i++){
        uint16_t next = (uint16_t)((head + 1u) % txQueueSize);
        if(next == tail) break;            // full: drop the rest
        txQueue[head] = (uint8_t)data[i];
        head = next;
    }

    usbSerialKick();
    return len;   // report everything as written so printf never retries or waits
}


void usbSerialKick(void){

    // Called from the main code and the USB interrupt, so don't let them overlap
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hcdc != NULL && hcdc->TxState == 0 && head != tail){

        // Send the part up to the wrap point (the rest goes next time)
        uint16_t end = (head > tail) ? head : (uint16_t)txQueueSize;
        uint16_t n = (uint16_t)(end - tail);
        if(n > txChunkSize) n = txChunkSize;

        memcpy(txChunk, &txQueue[tail], n);
        if(CDC_Transmit_FS(txChunk, n) == USBD_OK){
            tail = (uint16_t)((tail + n) % txQueueSize);
        }
    }

    __set_PRIMASK(primask);
}


void usbSerialTxComplete(void){
    usbSerialKick();
}


bool usbSerialConnected(void){
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;
}
