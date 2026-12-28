#include <atomic>

#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "esp-box.hpp"
#include "file_system.hpp"
#include "logger.hpp"

#include "painter.hpp"
#include "scene.hpp"

using espp::gltf::Result;

namespace {
const char *why(Result result) {
  switch (result) {
  case Result::Good:
    return "good";
  case Result::NoFile:
    return "there is no such file";
  case Result::NotGltf:
    return "it is no model";
  case Result::Damaged:
    return "it is damaged";
  case Result::NoMemory:
    return "it takes too much memory";
  case Result::Unsupported:
    return "it needs something that is not supported";
  case Result::Empty:
    return "there is nothing in it that can be drawn";
  }
  return "?";
}
} // namespace

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Simple3d", .level = espp::Logger::Verbosity::INFO});
  logger.info("Bootup");

  // The label is configured by menuconfig, and has to be the one in partitions.csv
  auto &fs = espp::FileSystem::get();
  logger.info("Partition {} at {}: {} of {} used", fs.get_partition_label(), fs.get_mount_point(),
              fs.human_readable(fs.get_used_space()), fs.human_readable(fs.get_total_space()));

  auto &box = espp::EspBox::get();
  if (!box.initialize_lcd()) {
    logger.error("Could not initialize the display");
    return;
  }
  static Painter painter;
  if (!painter.is_valid()) {
    logger.error("There is not enough internal memory");
    return;
  }

  static Scene scene(fs.get_root_path());
  for (const auto &model : scene.models())
    logger.info("Found model: {}", model.filename().string());
  logger.info("{} models. Press the button to go through them", scene.models().size());

  std::atomic<bool> pressed{false};
  if (!box.initialize_boot_button([&](const auto &event) {
        if (event.active)
          pressed = true;
      }))
    logger.error("Could not initialize the button");

  const auto now = [] { return esp_timer_get_time(); };
  const int64_t start = now();
  int64_t since = start;
  int pictures = 0;
  const auto tell = [&] {
    if (pictures == 0)
      return;
    const auto &counts = painter.renderer().counts();
    logger.info("{}: {:.1f} pictures a second, {} triangles", scene.name(),
                static_cast<float>(pictures) * 1e6f / static_cast<float>(now() - since),
                counts.triangles_drawn);
    if (counts.left_out > 0)
      logger.warn("There was no room for {} triangles or meshes: see Painter", counts.left_out);
  };
  while (true) {
    // (a button may bounce, so what comes right after a press is a part of it)
    if (pressed.exchange(false) && (pictures == 0 || now() - since > 250'000)) {
      tell();
      const int64_t begin = now();
      const Result result = scene.show_next();
      const auto &counts = scene.counts();
      if (result == Result::Good)
        logger.info("{}: {} triangles and {} textures in {} KB, read in {} ms", scene.name(),
                    counts.triangles, counts.textures, counts.bytes / 1024, (now() - begin) / 1000);
      else
        logger.error("No model: {}", why(result));
      if (counts.left_out + counts.pictures_left_out > 0)
        logger.warn("{} parts and {} pictures of it could not be read", counts.left_out,
                    counts.pictures_left_out);
      pictures = 0;
      since = now();
    }
    scene.draw(painter.renderer(), static_cast<float>(now() - start) / 1e6f);
    painter.show();
    pictures++;
    if (now() - since > 10'000'000) {
      tell();
      pictures = 0;
      since = now();
    }
  }
}
