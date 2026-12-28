#include "painter.hpp"

#include <esp_heap_caps.h>

#include "esp-box.hpp"

namespace render3d = espp::render3d;

namespace {
constexpr int kStripHeight = 24;
constexpr size_t kStripPixels = espp::EspBox::lcd_width() * kStripHeight;

uint16_t *strip_buffer(uint32_t caps) {
  return static_cast<uint16_t *>(heap_caps_malloc(kStripPixels * sizeof(uint16_t),
                                                  MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | caps));
}
} // namespace

Painter::Painter() {
  const render3d::Renderer::Config config{.width = espp::EspBox::lcd_width(),
                                          .height = espp::EspBox::lcd_height(),
                                          .strip_height = kStripHeight,
                                          .max_vertices = 2600,
                                          .max_triangles = 1800,
                                          .max_meshes = 64,
                                          .swap_bytes = true};
  const size_t needed = render3d::Renderer::memory_needed(config);
  memory_ =
      static_cast<std::byte *>(heap_caps_malloc(needed, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (memory_ == nullptr)
    return;
  renderer_ = std::make_unique<render3d::Renderer>(config, std::span(memory_, needed));
  valid_ = renderer_->is_valid();
  for (size_t core = 0; core < kCores; core++) {
    for (auto &buffer : pixels_[core]) {
      buffer = strip_buffer(MALLOC_CAP_DMA);
      valid_ = valid_ && buffer != nullptr;
    }
    depths_[core] = strip_buffer(0);
    valid_ = valid_ && depths_[core] != nullptr;
  }
  begin_ = xSemaphoreCreateBinary();
  done_ = xSemaphoreCreateBinary();
  valid_ = valid_ && begin_ != nullptr && done_ != nullptr;
  if (!valid_)
    return;
  other_core_ = espp::Task::make_unique(
      {.callback =
           [this](auto &, auto &, auto &) {
             if (xSemaphoreTake(begin_, pdMS_TO_TICKS(100)) == pdTRUE) {
               make_strips(1);
               xSemaphoreGive(done_);
             }
             return false;
           },
       .task_config = {.name = "strips", .stack_size_bytes = 4096, .priority = 5, .core_id = 1}});
  other_core_->start();
}

Painter::~Painter() {
  other_core_.reset();
  if (begin_ != nullptr)
    vSemaphoreDelete(begin_);
  if (done_ != nullptr)
    vSemaphoreDelete(done_);
  for (size_t core = 0; core < kCores; core++) {
    for (auto *buffer : pixels_[core])
      heap_caps_free(buffer);
    heap_caps_free(depths_[core]);
  }
  renderer_.reset();
  heap_caps_free(memory_);
}

void Painter::show() {
  next_strip_ = 0;
  xSemaphoreGive(begin_);
  make_strips(0);
  xSemaphoreTake(done_, portMAX_DELAY);
}

void Painter::make_strips(size_t core) {
  auto &box = espp::EspBox::get();
  for (size_t strip; (strip = next_strip_++) < renderer_->strips();) {
    uint16_t *pixels = pixels_[core][free_[core]];
    renderer_->render(strip, {pixels, kStripPixels}, {depths_[core], kStripPixels});
    const int first = renderer_->first_line(strip), last = first + renderer_->lines(strip) - 1;
    {
      // (this waits until what was sent before is on the display, and not for this one)
      std::scoped_lock lock(display_);
      box.write_lcd_lines(0, first, renderer_->config().width - 1, last,
                          reinterpret_cast<const uint8_t *>(pixels), 0);
    }
    free_[core] ^= 1;
  }
}
