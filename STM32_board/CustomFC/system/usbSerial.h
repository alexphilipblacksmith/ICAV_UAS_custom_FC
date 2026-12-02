#ifndef USBSERIAL_H
#define USBSERIAL_H

/* Text output over the board's own USB port (CDC virtual COM port).
 * Plug the board into the PC: it shows up as a COM port (Windows 10/11 needs no driver).
 * Open it in any serial terminal; the baud rate setting doesn't matter.
 *
 * Never blocks: text goes into a 2 KB queue and is sent in the background (USB interrupt).
 * Text written before the terminal is opened waits in the queue (start-up messages included);
 * if the queue is full, new text is dropped. With no USB cable (flying on battery) it just drops. */

#include <stdbool.h>

int usbSerialWrite(const char *data, int len);   // queues what fits, returns len
void usbSerialKick(void);                        // send queued text if USB is free (safe anywhere)
void usbSerialTxComplete(void);                  // called from usbd_cdc_if.c when a chunk is sent
bool usbSerialConnected(void);                   // enumerated by a PC

#endif // USBSERIAL_H
