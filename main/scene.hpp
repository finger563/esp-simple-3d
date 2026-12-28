#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "gltf.hpp"
#include "render3d.hpp"
#include "render3d_shapes.hpp"

#include "pictures.hpp"

/// What is on the display: a room with crates, or one of the models. The camera goes round it, and
/// it goes to and fro.
class Scene {
public:
  /// Begin with the room.
  /// @param files Where the directories `models` and `textures` are.
  explicit Scene(const std::filesystem::path &files);
  Scene(const Scene &) = delete; // (what is drawn looks at what it holds)
  Scene &operator=(const Scene &) = delete;

  /// The files of all models that there are: .glb, .gltf and .obj.
  const std::vector<std::filesystem::path> &models() const { return models_; }
  /// Show the next of them, or the room if it cannot be read.
  /// @return Whether it can, and if not, why.
  espp::gltf::Result show_next();
  /// What is shown: the name of a file, or "room".
  std::string name() const;
  /// What there is in the model that is shown.
  const espp::gltf::Model::Counts &counts() const { return model_.counts(); }

  /// Put it into a picture.
  /// @param seconds How long it has been going on.
  void draw(espp::render3d::Renderer &renderer, float seconds) const;

private:
  void draw_room(espp::render3d::Renderer &renderer, float angle) const;
  void draw_model(espp::render3d::Renderer &renderer, float angle) const;
  void draw_axes(espp::render3d::Renderer &renderer) const;
  void make_axes(float length);

  std::vector<std::filesystem::path> models_{};
  size_t next_{0};
  bool in_room_{true};
  espp::gltf::Model model_{};

  Picture box_{}, stone_{}, wood_{}, ceiling_{};
  espp::render3d::Shape room_{}, crate_{}, small_crate_{};
  std::array<std::vector<uint16_t>, 3> inward_{}; ///< the triangles of walls, floor and ceiling
  std::array<espp::render3d::Shape, 6> axes_{};   ///< those from the origin, and then the other way
};
