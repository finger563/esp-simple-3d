#include "scene.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <system_error>

#include "obj.hpp"

namespace render3d = espp::render3d;
using render3d::Vector;

namespace {
constexpr float kPi = std::numbers::pi_v<float>;
constexpr render3d::Light kLight{.direction = Vector(0.4f, 0.9f, 0.5f), .ambient = 0.5f};

/// Half the size of the room, whose floor is a little below the origin.
constexpr float kHalf = 75, kFloor = -10;
constexpr float kCrate = 15, kSmallCrate = 5; // half as wide
constexpr float kRoomAxes = 40;

const Vector kSmallCratePlace(-10, kFloor + kSmallCrate, 22);

/// Where something is that goes round the vertical through the origin.
Vector round(float angle, float away, float height) {
  return Vector(std::cos(angle) * away, height, std::sin(angle) * away);
}
render3d::Material look_of(const Picture &picture, bool lit) {
  // (grey, if there is no picture)
  return {.texture = picture.texture.is_valid() ? &picture.texture : nullptr,
          .color = render3d::rgb565(128, 128, 128),
          .lit = lit};
}
} // namespace

Scene::Scene(const std::filesystem::path &files) {
  std::error_code error;
  for (const auto &entry : std::filesystem::directory_iterator(files / "models", error)) {
    const auto kind = entry.path().extension();
    // (what begins with a dot is not a model, but what macOS puts beside one)
    if ((kind == ".glb" || kind == ".gltf" || kind == ".obj") &&
        !entry.path().filename().string().starts_with('.'))
      models_.push_back(entry.path());
  }
  std::sort(models_.begin(), models_.end());

  box_.load(files / "textures" / "box.jpg");
  stone_.load(files / "textures" / "stone.jpg");
  wood_.load(files / "textures" / "wood.jpg");
  ceiling_.load(files / "textures" / "ceiling.jpg");

  crate_ = render3d::make_box(Vector(kCrate, kCrate, kCrate));
  small_crate_ = render3d::make_box(Vector(kSmallCrate, kSmallCrate, kSmallCrate));
  // the room is a box that is seen from inside, so its triangles go round the other way
  room_ = render3d::make_box(Vector(kHalf, kHalf, kHalf), Vector(0, kFloor + kHalf, 0));
  for (size_t i = 0; i < room_.triangles.size(); i += 3) {
    const float up = room_.vertices[room_.triangles[i]].normal.y();
    auto &triangles = inward_[up == 0 ? 0 : (up < 0 ? 1 : 2)];
    triangles.insert(triangles.end(),
                     {room_.triangles[i], room_.triangles[i + 2], room_.triangles[i + 1]});
  }
  make_axes(kRoomAxes);
}

void Scene::make_axes(float length) {
  for (size_t i = 0; i < axes_.size(); i++) {
    const size_t axis = i % 3;
    Vector half = Vector(1, 1, 1) * (length * 0.005f), middle;
    half[axis] = length / 2;
    middle[axis] = i < 3 ? length / 2 : -length / 2;
    axes_[i] = render3d::make_box(half, middle);
  }
}

espp::gltf::Result Scene::show_next() {
  in_room_ = true;
  model_ = {}; // (there may not be enough memory for two of them)
  make_axes(kRoomAxes);
  if (models_.empty())
    return espp::gltf::Result::NoFile;
  const auto &path = models_[next_];
  next_ = (next_ + 1) % models_.size();
  espp::gltf::Model::Config config;
  config.to_middle = true;
  config.most_bytes = 4 * 1024 * 1024;
  config.decode_picture = decode_jpeg;
  const auto result = path.extension() == ".obj" ? model_.load(glb_of_obj(path), config)
                                                 : model_.load_file(path.string(), config);
  in_room_ = result != espp::gltf::Result::Good;
  if (!in_room_)
    make_axes(1.2f * model_.half().magnitude());
  return result;
}

std::string Scene::name() const {
  return in_room_ ? "room"
                  : models_[(next_ + models_.size() - 1) % models_.size()].filename().string();
}

void Scene::draw(render3d::Renderer &renderer, float seconds) const {
  // once round in about 13 s
  const float angle = std::fmod(seconds * 0.5f, 2 * kPi);
  if (in_room_)
    draw_room(renderer, angle);
  else
    draw_model(renderer, angle);
}

void Scene::draw_room(render3d::Renderer &renderer, float angle) const {
  auto camera = render3d::Camera::looking(round(angle, 50, 25), {});
  camera.field_of_view = kPi / 2;
  renderer.begin(camera, kLight);
  // (it is a quarter turn behind the camera, so the two do not meet)
  const float along = std::sin(angle) * 40;
  renderer.draw(crate_.mesh(), {.origin = Vector(along, kFloor + kCrate, 0)}, look_of(box_, true));
  renderer.draw(small_crate_.mesh(), {.origin = kSmallCratePlace}, look_of(box_, true));
  draw_axes(renderer);
  const std::array<const Picture *, 3> pictures{&stone_, &wood_, &ceiling_};
  for (size_t i = 0; i < inward_.size(); i++)
    renderer.draw(render3d::Mesh::of(room_.vertices, inward_[i]), {}, look_of(*pictures[i], false));
}

void Scene::draw_model(render3d::Renderer &renderer, float angle) const {
  const float size = model_.half().magnitude(); // of a ball round it
  auto camera = render3d::Camera::looking(round(angle, 1.9f * size, 0.8f * size), {});
  camera.nearest = size / 50;
  camera.furthest = size * 10;
  renderer.begin(camera, kLight);
  model_.draw(renderer, {.origin = Vector(std::sin(angle) * 0.3f * size, 0, 0)});
  draw_axes(renderer);
}

void Scene::draw_axes(render3d::Renderer &renderer) const {
  using render3d::rgb565;
  static constexpr std::array<uint16_t, 6> kColors{rgb565(255, 0, 0), rgb565(0, 255, 0),
                                                   rgb565(0, 0, 255), rgb565(90, 0, 0),
                                                   rgb565(0, 90, 0),  rgb565(0, 0, 90)};
  for (size_t i = 0; i < axes_.size(); i++)
    renderer.draw(axes_[i].mesh(), {}, {.color = kColors[i], .lit = false});
}
