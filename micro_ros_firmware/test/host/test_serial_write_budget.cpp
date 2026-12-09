#include <cassert>
#include <cstdint>
#include <cstdio>
#include "serial_write_budget.h"

struct Port {
  uint32_t now = 0;
  int free = 0;
  size_t sent = 0;
  serial_write_ports_t ports() {
    return {this, [](void *p) { return static_cast<Port *>(p)->now; },
      [](void *p) { return static_cast<Port *>(p)->free; },
      [](void *p, const uint8_t *, size_t n) {
        auto &s = *static_cast<Port *>(p);
        assert(n <= static_cast<size_t>(s.free));
        s.free -= static_cast<int>(n); s.sent += n; return n;
      }, [](void *p) { ++static_cast<Port *>(p)->now; }};
  }
};
int main() {
  uint8_t data[16] = {};
  Port p; auto ports = p.ports();
  assert(serial_write_until(&ports, data, 16, 2) == 0);
  assert(p.now == 2);
  p = {UINT32_MAX - 1, 4, 0}; ports = p.ports();
  assert(serial_write_until(&ports, data, 16, 1) == 4);
  assert(p.now == 1 && p.sent == 4);
  p = {100, 16, 0}; ports = p.ports();
  assert(serial_write_until(&ports, data, 8, 102) == 8);
  p.now = 102;
  assert(serial_write_until(&ports, data, 8, 102) == 8);
  assert(serial_write_until(&ports, data, 8, 102) == 0);
  assert(p.now == 102);
  p.now = 101;
  p.free = 8;
  assert(serial_write_until(&ports, data, 8, 102) == 8);

  // serial_write_wait_space: 空间充足时即使已到截止时间也立即返回 true
  p = {102, 4096, 0}; ports = p.ports();
  assert(serial_write_wait_space(&ports, 4096, 102) == true);
  assert(p.now == 102);

  // 空间不足且超时：等待至截止时间返回 false，不写入任何字节
  p = {100, 512, 0}; ports = p.ports();
  assert(serial_write_wait_space(&ports, 4096, 102) == false);
  assert(p.now == 102 && p.sent == 0);

  // 跨 UINT32_MAX 回绕不误判
  p = {UINT32_MAX - 1, 512, 0}; ports = p.ports();
  assert(serial_write_wait_space(&ports, 4096, 1) == false);
  assert(p.now == 1 && p.sent == 0);

  // 等待过程中空间释放后立即返回 true
  struct WaitRelease {
    uint32_t now = 10;
    int free = 100;
    static void step(void *ctx) {
      auto *s = static_cast<WaitRelease *>(ctx);
      ++s->now;
      if (s->now == 12) s->free = 4096;
    }
  } wr;
  serial_write_ports_t wr_ports = {
    &wr,
    [](void *ctx) { return static_cast<WaitRelease *>(ctx)->now; },
    [](void *ctx) { return static_cast<WaitRelease *>(ctx)->free; },
    [](void *, const uint8_t *, size_t) -> size_t { return 0U; },
    WaitRelease::step,
  };
  assert(serial_write_wait_space(&wr_ports, 4096, 15) == true);
  assert(wr.now == 12);

  std::puts("test_serial_write_budget: ok");
}
