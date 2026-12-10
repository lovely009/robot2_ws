#include "serial_write_budget.h"
bool serial_write_wait_space(const serial_write_ports_t *ports,
    size_t min_space, uint32_t deadline_ms) {
  if (ports == NULL || ports->available == NULL ||
      ports->now_ms == NULL || ports->wait == NULL) {
    return false;
  }
  for (;;) {
    const int space = ports->available(ports->context);
    if (space >= 0 && (size_t)space >= min_space) return true;
    const uint32_t remaining = deadline_ms - ports->now_ms(ports->context);
    if (remaining == 0U || remaining >= 0x80000000U) return false;
    ports->wait(ports->context);
  }
}
size_t serial_write_until(const serial_write_ports_t *ports,
    const uint8_t *data, size_t size, uint32_t deadline_ms) {
  if (ports == NULL || ports->available == NULL || ports->write == NULL ||
      ports->now_ms == NULL || ports->wait == NULL ||
      (size > 0U && data == NULL)) {
    return 0U;
  }
  size_t sent = 0U;
  while (sent < size) {
    const int space = ports->available(ports->context);
    if (space <= 0) {
      const uint32_t remaining = deadline_ms - ports->now_ms(ports->context);
      if (remaining == 0U || remaining >= 0x80000000U) break;
      ports->wait(ports->context);
      continue;
    }
    const size_t part = size - sent < (size_t)space ? size - sent : (size_t)space;
    const size_t n = ports->write(ports->context, data + sent, part);
    if (n == 0U || n > part) break;
    sent += n;
  }
  return sent;
}
