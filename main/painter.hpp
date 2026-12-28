#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "render3d.hpp"
#include "task.hpp"

/// Brings pictures to the display, strip by strip, with both cores.
///
/// Each core makes strips and sends them, whichever is next, until there are none left. It has two
/// buffers: while one is on its way to the display it fills the other. All of that is in internal
/// memory, which is a lot faster than the external one, so there is no frame buffer.
class Painter {
public:
  /// The display has to be initialized. If is_valid() says no, there is not enough memory.
  Painter();
  ~Painter();
  Painter(const Painter &) = delete;
  Painter &operator=(const Painter &) = delete;

  bool is_valid() const { return valid_; }
  /// What to draw into, between two calls of show().
  espp::render3d::Renderer &renderer() { return *renderer_; }
  /// Show what was drawn. When it returns, the last two strips may still be on their way.
  void show();

private:
  static constexpr size_t kCores = 2;
  void make_strips(size_t core);

  bool valid_{false};
  std::byte *memory_{nullptr};
  std::unique_ptr<espp::render3d::Renderer> renderer_{};
  std::array<std::array<uint16_t *, 2>, kCores> pixels_{};
  std::array<uint16_t *, kCores> depths_{};
  std::array<size_t, kCores> free_{}; ///< which of its two buffers a core fills next
  std::atomic<size_t> next_strip_{0};
  std::mutex display_{};
  SemaphoreHandle_t begin_{nullptr}, done_{nullptr};
  std::unique_ptr<espp::Task> other_core_{};
};
