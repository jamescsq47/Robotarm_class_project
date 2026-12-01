#include "serial_link.h"
#include "lidar_link.h"
#include "usart.h"
#include <string.h>

#define RX_SIZE 1024U
#define RX_BUDGET 192U
#define PARTIAL_TIMEOUT_MS 1000U

typedef struct {
  UART_HandleTypeDef *uart;
  uint8_t byte;
  uint8_t ring[RX_SIZE];
  volatile uint16_t head, tail;
  volatile bool fault, restart, isr_discard, boundary;
  uint16_t length;
  bool discard;
  uint32_t last_byte_ms;
  char line[SERIAL_LINE_SIZE];
  uint8_t tx[SERIAL_TX_SIZE];
  volatile bool sending;
} Link;

static Link links[LINK_COUNT] = {
  [LINK_PC] = {.uart = &huart3, .boundary = true},
  [LINK_PI] = {.uart = &huart2, .boundary = true},
  [LINK_ZIGBEE] = {.uart = &huart5, .boundary = true}
};
static volatile uint8_t emergency;

static void FlushRx(Link *link)
{
  link->tail = link->head;
  link->length = 0U;
  link->discard = false;
  link->isr_discard = !link->boundary;
}

void Serial_Init(void)
{
  for (unsigned i = 0U; i < LINK_COUNT; ++i) links[i].restart = true;
  Serial_Service();
}

void Serial_Service(void)
{
  for (unsigned i = 0U; i < LINK_COUNT; ++i) {
    Link *link = &links[i];
    if (!link->restart) continue;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    (void)HAL_UART_AbortReceive(link->uart);
    __HAL_UART_CLEAR_OREFLAG(link->uart);
    link->restart = HAL_UART_Receive_IT(link->uart, &link->byte, 1U) != HAL_OK;
    __set_PRIMASK(mask);
  }
}

bool Serial_CanWrite(SerialLink id) { return !links[id].sending; }

bool Serial_Send(SerialLink id, const char *text)
{
  Link *link = &links[id];
  size_t size = strlen(text);
  if (link->sending || size == 0U || size > sizeof(link->tx)) return false;
  memcpy(link->tx, text, size);
  link->sending = true;
  if (HAL_UART_Transmit_IT(link->uart, link->tx, (uint16_t)size) == HAL_OK) return true;
  link->sending = false;
  return false;
}

uint8_t Serial_TakeEmergency(void)
{
  if (emergency == 0U) return 0U;
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint8_t sources = emergency;
  emergency = 0U;
  FlushRx(&links[LINK_PC]);
  FlushRx(&links[LINK_PI]);
  __set_PRIMASK(mask);
  return sources;
}

LineResult Serial_ReadLine(SerialLink id, uint32_t now, const char **line)
{
  Link *link = &links[id];
  for (unsigned i = 0U; i < RX_BUDGET; ++i) {
    /* Check fault and take one byte atomically. A dropped byte cannot silently
       change a numeric argument or join the two sides of a damaged line. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (link->fault) {
      FlushRx(link);
      link->fault = false;
      __set_PRIMASK(mask);
      return LINE_INVALID;
    }
    if (link->tail == link->head) {
      __set_PRIMASK(mask);
      break;
    }
    uint8_t c = link->ring[link->tail];
    link->tail = (uint16_t)((link->tail + 1U) % RX_SIZE);
    __set_PRIMASK(mask);

    link->last_byte_ms = now;
    if (c == '\r' || c == '\n') {
      bool invalid = link->discard;
      uint16_t length = link->length;
      link->discard = false;
      link->length = 0U;
      if (invalid) return LINE_INVALID;
      if (length == 0U) continue;
      link->line[length] = '\0';
      *line = link->line;
      return LINE_READY;
    }
    if (link->discard) continue;
    if ((c != '\t' && (c < 32U || c > 126U)) || link->length >= sizeof(link->line) - 1U) {
      link->discard = true;
    } else {
      link->line[link->length++] = (char)c;
    }
  }

  if (link->length != 0U && !link->discard && now - link->last_byte_ms >= PARTIAL_TIMEOUT_MS) {
    link->discard = true;
    link->length = 0U;
    return LINE_INVALID;
  }
  return LINE_NONE;
}

static void ReceiveByte(unsigned id)
{
  Link *link = &links[id];
  uint8_t c = link->byte;
  link->boundary = (c == '\r' || c == '\n');
  if (id != LINK_ZIGBEE && c == '!') {
    emergency |= (uint8_t)(1U << id);
    link->isr_discard = true;
    return;
  }
  if (link->isr_discard) {
    if (link->boundary) link->isr_discard = false;
    return;
  }

  uint16_t next = (uint16_t)((link->head + 1U) % RX_SIZE);
  if (next == link->tail) {
    link->fault = true;
    link->isr_discard = !link->boundary;
    return;
  }
  link->ring[link->head] = c;
  link->head = next;
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart4) Lidar_DmaBoundary();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart4) {
    Lidar_DmaBoundary();
    return;
  }
  for (unsigned i = 0U; i < LINK_COUNT; ++i) {
    Link *link = &links[i];
    if (uart != link->uart) continue;
    if (uart->ErrorCode == HAL_UART_ERROR_NONE) {
      ReceiveByte(i);
      if (HAL_UART_Receive_IT(uart, &link->byte, 1U) != HAL_OK) {
        link->fault = true;
        link->restart = true;
      }
    }
    return;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
  for (unsigned i = 0U; i < LINK_COUNT; ++i) {
    if (uart == links[i].uart) links[i].sending = false;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart4) {
    Lidar_UartFault();
    return;
  }
  for (unsigned i = 0U; i < LINK_COUNT; ++i) {
    Link *link = &links[i];
    if (uart != link->uart) continue;
    link->fault = true;
    link->restart = true;
    link->boundary = false;
    link->isr_discard = true;
    return;
  }
}
