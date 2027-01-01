/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Authors:
 * Dominic Clifton - Serial port abstraction, Separation of common STM32 code for cleanflight, various cleanups.
 * Hamasaki/Timecop - Initial baseflight code
*/
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>

#include "platform.h"

#include "build/build_config.h"

#include "common/utils.h"

#include "io/serial.h"
#include "serial_tcp.h"

#define BASE_PORT 5760

static const struct serialPortVTable tcpVTable; // Forward
static tcpPort_t tcpSerialPorts[SERIAL_PORT_COUNT];
static bool tcpPortInitialized[SERIAL_PORT_COUNT];
static bool tcpStart = false;
bool tcpIsStart(void) {
    return tcpStart;
}
static void onData(dyad_Event *e) {
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    tcpDataIn(s, (uint8_t*)e->data, e->size);
}
// Why a client connection ends, logged before the close: peer closed, a
// receive/send error, or a stream timeout.
static void onStreamProblem(dyad_Event *e) {
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    fprintf(stderr, "[ERR]UART%u: %s\n", s->id + 1, e->msg ? e->msg : "?");
}

static void onClose(dyad_Event *e) {
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    s->clientCount--;
    s->conn = NULL;
    fprintf(stderr, "[CLS]UART%u: %d,%d\n", s->id + 1, s->connected, s->clientCount);
    if (s->clientCount == 0) {
        s->connected = false;
    }
}
static void onAccept(dyad_Event *e) {
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    fprintf(stderr, "New connection on UART%u, %d\n", s->id + 1, s->clientCount);

    s->connected = true;
    if (s->clientCount > 0) {
        dyad_close(e->remote);
        return;
    }
    s->clientCount++;
    fprintf(stderr, "[NEW]UART%u: %d,%d\n", s->id + 1, s->connected, s->clientCount);
    // Discard any bytes left over from a previous client's connection (e.g.
    // a reply that was still queued in the tx buffer when that client
    // disconnected). Without this, stale bytes get prepended to the new
    // client's first read, corrupting the MSP stream. The firmware may be
    // using either ring right now, so each is reset under its own lock:
    // - RX: onAccept() runs inside dyad_update(), with dyadLock held, and
    //   onData() already takes rxLock there; dyadLock -> rxLock is the only
    //   order in use, so taking rxLock here is safe.
    // - TX: tcpDataOut() takes txLock -> dyadLock, so taking txLock here
    //   (dyadLock -> txLock) could deadlock. Flag the discard instead; the
    //   writer drops the stale bytes under txLock before it adds new ones.
    pthread_mutex_lock(&s->rxLock);
    s->port.rxBufferHead = 0;
    s->port.rxBufferTail = 0;
    pthread_mutex_unlock(&s->rxLock);
    __atomic_store_n(&s->txDiscard, true, __ATOMIC_RELEASE);
    s->conn = e->remote;
    dyad_setNoDelay(e->remote, 1);
    dyad_setTimeout(e->remote, 120);
    dyad_addListener(e->remote, DYAD_EVENT_DATA, onData, e->udata);
    dyad_addListener(e->remote, DYAD_EVENT_CLOSE, onClose, e->udata);
    dyad_addListener(e->remote, DYAD_EVENT_ERROR, onStreamProblem, e->udata);
    dyad_addListener(e->remote, DYAD_EVENT_TIMEOUT, onStreamProblem, e->udata);
}
static tcpPort_t* tcpReconfigure(tcpPort_t *s, int id)
{
    if (tcpPortInitialized[id]) {
        fprintf(stderr, "port is already initialized!\n");
        return s;
    }

    if (pthread_mutex_init(&s->txLock, NULL) != 0) {
        fprintf(stderr, "TX mutex init failed - %d\n", errno);
        // TODO: clean up & re-init
        return NULL;
    }
    if (pthread_mutex_init(&s->rxLock, NULL) != 0) {
        fprintf(stderr, "RX mutex init failed - %d\n", errno);
        // TODO: clean up & re-init
        return NULL;
    }

    tcpStart = true;
    tcpPortInitialized[id] = true;

    s->connected = false;
    s->clientCount = 0;
    s->id = id;
    s->conn = NULL;
    simDyadLock();
    s->serv = dyad_newStream();
    dyad_setNoDelay(s->serv, 1);
    dyad_addListener(s->serv, DYAD_EVENT_ACCEPT, onAccept, s);

    const unsigned port = BASE_PORT + simInstancePortOffset() + id + 1;     // SITL_INSTANCE
    if (dyad_listenEx(s->serv, "0.0.0.0", port, 10) == 0) {
        fprintf(stderr, "bind port %u for UART%u\n", port, (unsigned)id + 1);
    } else {
        fprintf(stderr, "bind port %u for UART%u failed!!\n", port, (unsigned)id + 1);
    }
    simDyadUnlock();
    return s;
}

serialPort_t *serTcpOpen(int id, serialReceiveCallbackPtr rxCallback, void *rxCallbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    tcpPort_t *s = NULL;

#if defined(USE_UART1) || defined(USE_UART2) || defined(USE_UART3) || defined(USE_UART4) || defined(USE_UART5) || defined(USE_UART6) || defined(USE_UART7) || defined(USE_UART8)
    if (id >= 0 && id < SERIAL_PORT_COUNT) {
    s = tcpReconfigure(&tcpSerialPorts[id], id);
    }
#endif
    if (!s)
        return NULL;

    s->port.vTable = &tcpVTable;

    // common serial initialisation code should move to serialPort::init()
    s->port.rxBufferHead = s->port.rxBufferTail = 0;
    s->port.txBufferHead = s->port.txBufferTail = 0;
    s->port.rxBufferSize = RX_BUFFER_SIZE;
    s->port.txBufferSize = TX_BUFFER_SIZE;
    s->port.rxBuffer = s->rxBuffer;
    s->port.txBuffer = s->txBuffer;

    // callback works for IRQ-based RX ONLY
    s->port.rxCallback = rxCallback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;

    return (serialPort_t *)s;
}

uint32_t tcpTotalRxBytesWaiting(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t*)instance;
    uint32_t count;
    pthread_mutex_lock(&s->rxLock);
    if (s->port.rxBufferHead >= s->port.rxBufferTail) {
        count = s->port.rxBufferHead - s->port.rxBufferTail;
    } else {
        count = s->port.rxBufferSize + s->port.rxBufferHead - s->port.rxBufferTail;
    }
    pthread_mutex_unlock(&s->rxLock);

    return count;
}

// With txLock held: drop what a previous client left in the TX ring (see onAccept()).
static void tcpTxDiscardLocked(tcpPort_t *s)
{
    if (__atomic_exchange_n(&s->txDiscard, false, __ATOMIC_ACQUIRE)) {
        s->port.txBufferHead = 0;
        s->port.txBufferTail = 0;
    }
}

uint32_t tcpTotalTxBytesFree(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t*)instance;
    uint32_t bytesUsed;

    pthread_mutex_lock(&s->txLock);
    tcpTxDiscardLocked(s);
    if (s->port.txBufferHead >= s->port.txBufferTail) {
        bytesUsed = s->port.txBufferHead - s->port.txBufferTail;
    } else {
        bytesUsed = s->port.txBufferSize + s->port.txBufferHead - s->port.txBufferTail;
    }
    uint32_t bytesFree = (s->port.txBufferSize - 1) - bytesUsed;
    pthread_mutex_unlock(&s->txLock);

    return bytesFree;
}

bool isTcpTransmitBufferEmpty(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->txLock);
    tcpTxDiscardLocked(s);
    bool isEmpty = s->port.txBufferTail == s->port.txBufferHead;
    pthread_mutex_unlock(&s->txLock);
    return isEmpty;
}

uint8_t tcpRead(serialPort_t *instance)
{
    uint8_t ch;
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->rxLock);

    ch = s->port.rxBuffer[s->port.rxBufferTail];
    if (s->port.rxBufferTail + 1 >= s->port.rxBufferSize) {
        s->port.rxBufferTail = 0;
    } else {
        s->port.rxBufferTail++;
    }
    pthread_mutex_unlock(&s->rxLock);

    return ch;
}

void tcpWrite(serialPort_t *instance, uint8_t ch)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->txLock);
    tcpTxDiscardLocked(s);

    s->port.txBuffer[s->port.txBufferHead] = ch;
    if (s->port.txBufferHead + 1 >= s->port.txBufferSize) {
        s->port.txBufferHead = 0;
    } else {
        s->port.txBufferHead++;
    }
    pthread_mutex_unlock(&s->txLock);

    tcpDataOut(s);
}

void tcpDataOut(tcpPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    // Fast unlocked pre-check to avoid taking locks in the common case where
    // the connection is already known to be closed.
    if (s->conn == NULL) return;
    pthread_mutex_lock(&s->txLock);
    tcpTxDiscardLocked(s);

    simDyadLock();
    // Re-check s->conn now that dyadLock is held: onClose() (which nulls
    // s->conn and lets destroyClosedStreams() free the underlying
    // dyad_Stream) only ever runs from within dyad_update(), which is itself
    // entirely wrapped by dyadLock. Without this re-check, the connection
    // could be closed/freed by the tcpThread between the unlocked check
    // above and the dyad_write() calls below, turning s->conn into a
    // dangling pointer and causing a use-after-free.
    if (s->conn != NULL) {
        if (s->port.txBufferHead < s->port.txBufferTail) {
            // send data till end of buffer
            int chunk = s->port.txBufferSize - s->port.txBufferTail;
            dyad_write(s->conn, (const void *)&s->port.txBuffer[s->port.txBufferTail], chunk);
            s->port.txBufferTail = 0;
        }
        int chunk = s->port.txBufferHead - s->port.txBufferTail;
        if (chunk)
            dyad_write(s->conn, (const void*)&s->port.txBuffer[s->port.txBufferTail], chunk);
        s->port.txBufferTail = s->port.txBufferHead;
    }
    simDyadUnlock();

    pthread_mutex_unlock(&s->txLock);
}

void tcpDataIn(tcpPort_t *instance, uint8_t* ch, int size)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->rxLock);

    while (size--) {
//        printf("%c", *ch);
        s->port.rxBuffer[s->port.rxBufferHead] = *(ch++);
        if (s->port.rxBufferHead + 1 >= s->port.rxBufferSize) {
            s->port.rxBufferHead = 0;
        } else {
            s->port.rxBufferHead++;
        }
    }
    pthread_mutex_unlock(&s->rxLock);
//    printf("\n");
}

// A port opened with an rxCallback (serial RX: CRSF, SBUS, ...) is fed byte by
// byte from an interrupt on a board and never read with serialRead(). The
// socket thread only buffers; the main loop hands the buffered bytes to the
// callback here, so the callback runs on the firmware's own thread and never
// concurrently with it.
void tcpProcessRxCallbacks(void)
{
    for (int id = 0; id < SERIAL_PORT_COUNT; id++) {
        tcpPort_t *s = &tcpSerialPorts[id];
        if (!tcpPortInitialized[id] || !s->port.rxCallback) {
            continue;
        }
        // Only what was waiting at the start of this pass: a sender that keeps
        // the ring topped up must not hold the main loop (and the lockstep
        // reply after this) here. Later bytes wait for the next pass.
        for (uint32_t n = tcpTotalRxBytesWaiting(&s->port); n > 0; n--) {
            s->port.rxCallback(tcpRead(&s->port), s->port.rxCallbackData);
        }
    }
}

// TCP has no baud rate and both directions: only what the drivers read back is kept
static void tcpSetBaudRate(serialPort_t *instance, uint32_t baudRate)
{
    instance->baudRate = baudRate;
}

static void tcpSetMode(serialPort_t *instance, portMode_e mode)
{
    instance->mode = mode;
}

static const struct serialPortVTable tcpVTable = {
        .serialWrite = tcpWrite,
        .serialTotalRxWaiting = tcpTotalRxBytesWaiting,
        .serialTotalTxFree = tcpTotalTxBytesFree,
        .serialRead = tcpRead,
        .serialSetBaudRate = tcpSetBaudRate,
        .isSerialTransmitBufferEmpty = isTcpTransmitBufferEmpty,
        .setMode = tcpSetMode,
        .setCtrlLineStateCb = NULL,
        .setBaudRateCb = NULL,
        .writeBuf = NULL,
        .beginWrite = NULL,
        .endWrite = NULL,
};
