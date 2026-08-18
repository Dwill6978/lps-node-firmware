// USB communication wrapper

#include <stdbool.h>
#include <stdint.h>

#include "usbd_conf.h"
#include "usbd_cdc_if.h"

#define INITBUFFER_LEN 1024

static char initBuffer[INITBUFFER_LEN];
static int initPtr = 0;

static bool isInit = false;

int usbcommRead(char* buffer, size_t len)
{
  return CDC_Read(buffer, len);
}

void usbcommWrite(char *data, int len)
{
  if (isInit) {
    // Always queue to CDC. The DTR-based USBD_IsSerialConnected() gate is
    // unreliable over Parallels USB passthrough (control line state is not
    // consistently propagated), which silently dropped all post-init prints.
    // CDC_Write uses a 0-timeout queue push, so any chars that don't fit are
    // dropped naturally without blocking.
    CDC_Write(data, len);
  } else {
    for(int i=0; initPtr<INITBUFFER_LEN && i<len; i++,initPtr++) {
      initBuffer[initPtr] = data[i];
    }
  }
}

void usbcommSetSystemStarted(bool init)
{
  isInit = init;
}

void usbcommPrintWelcomeMessage()
{
  static bool wasConnected;

  if (isInit) {
    if (wasConnected != USBD_IsSerialConnected()) {
      if (USBD_IsSerialConnected()) {
        CDC_Write(initBuffer, initPtr);
      }
    }
    wasConnected = USBD_IsSerialConnected();
  }
}
