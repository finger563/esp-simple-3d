#include "object.hpp"
#include "esp_heap_caps.h"

#include <algorithm>

// Constructor
Object::Object() {
  velocity = Vector3D(0, 0, 0);
  position = Point3D(0, 0, 0);
  theta = 0;
  phi = 0;
  rx = 0;
  ry = 0;
  rz = 0;
  tex = nullptr;
  texWidth = 0;
  texHeight = 0;
  meshTransform.SetIdentity();
}

Object::~Object() { ReleaseOwnedTextures(); }

Object::Object(const Object &other) {
  // Copy geometry and state; do NOT copy texture ownership list.
  *this = other;
  this->ownedTextures.clear();
}

Object &Object::operator=(const Object &other) {
  if (this == &other)
    return *this;
  // Free any textures we own before overwriting our geometry/state
  ReleaseOwnedTextures();
  // Geometry and transforms
  this->meshes = other.meshes;
  this->meshTransform = other.meshTransform;
  this->position = other.position;
  this->heading = other.heading;
  this->velocity = other.velocity;
  this->theta = other.theta;
  this->phi = other.phi;
  this->rx = other.rx;
  this->ry = other.ry;
  this->rz = other.rz;
  this->tex = other.tex;
  this->texWidth = other.texWidth;
  this->texHeight = other.texHeight;
  // Do not copy ownership; ownedTextures remains as-is
  return *this;
}

Object::Object(Object &&other) noexcept {
  // Move geometry/state
  this->meshes = std::move(other.meshes);
  this->meshTransform = other.meshTransform;
  this->position = other.position;
  this->heading = other.heading;
  this->velocity = other.velocity;
  this->theta = other.theta;
  this->phi = other.phi;
  this->rx = other.rx;
  this->ry = other.ry;
  this->rz = other.rz;
  this->tex = other.tex;
  this->texWidth = other.texWidth;
  this->texHeight = other.texHeight;
  // Transfer ownership list
  this->ownedTextures = std::move(other.ownedTextures);
  other.ownedTextures.clear();
}

Object &Object::operator=(Object &&other) noexcept {
  if (this == &other)
    return *this;
  // Free our owned textures before taking over other's
  ReleaseOwnedTextures();
  this->meshes = std::move(other.meshes);
  this->meshTransform = other.meshTransform;
  this->position = other.position;
  this->heading = other.heading;
  this->velocity = other.velocity;
  this->theta = other.theta;
  this->phi = other.phi;
  this->rx = other.rx;
  this->ry = other.ry;
  this->rz = other.rz;
  this->tex = other.tex;
  this->texWidth = other.texWidth;
  this->texHeight = other.texHeight;
  this->ownedTextures = std::move(other.ownedTextures);
  other.ownedTextures.clear();
  return *this;
}

// Alternate texture, veloctity, heading, position
Object::Object(const unsigned short *texture, const int texWid, const int texHgt,
               const Vector3D &vel, Point3D pos, float _rx, float _ry, float _rz) {
  velocity = vel;
  position = pos;
  theta = 0;
  phi = 0;
  tex = texture;
  texWidth = texWid;
  texHeight = texHgt;
  rx = _rx;
  ry = _ry;
  rz = _rz;
  meshTransform.SetIdentity();
}

void Object::Transform(Matrix &m) {
  // Accumulate local mesh transform (rotation/scale)
  meshTransform = meshTransform * m;
}

void Object::Translate(Vector3D &v) {
  // For meshes, keep translation in position to be applied at draw time
  position = position + v;
}

void Object::RotateToHeading() {
  float r = cosf(phi);
  float x = r * sinf(theta), y = sinf(phi), z = r * cosf(theta);
  Vector3D forward = normalize(Vector3D(x, y, z));
  Vector3D up = normalize(Vector3D(0, 1, 0));
  Vector3D right = normalize(Cross(up, forward));
  up = normalize(Cross(forward, right));
  Matrix m = Matrix();
  m[0][0] = right.x;
  m[0][1] = right.y;
  m[0][2] = right.z;
  m[1][0] = up.x;
  m[1][1] = up.y;
  m[1][2] = up.z;
  m[2][0] = forward.x;
  m[2][1] = forward.y;
  m[2][2] = forward.z;
  Transform(m);
}

void Object::RotateToHeading(const Vector3D &changeUp) {
  float r = cosf(phi);
  float x = r * sinf(theta), y = sinf(phi), z = r * cosf(theta);
  Vector3D forward = normalize(Vector3D(x, y, z));
  Vector3D up = normalize(changeUp);
  Vector3D right = normalize(Cross(up, forward));
  up = normalize(Cross(forward, right));
  Matrix m = Matrix();
  m[0][0] = right.x;
  m[0][1] = right.y;
  m[0][2] = right.z;
  m[1][0] = up.x;
  m[1][1] = up.y;
  m[1][2] = up.z;
  m[2][0] = forward.x;
  m[2][1] = forward.y;
  m[2][2] = forward.z;
  Transform(m);
}

void Object::GenerateCube(float size) {
  GenerateRectangularPrism(Vector3D(size, size, size), Matrix::Identity());
}

void Object::GenerateCube(float size, const Vector3D &color) {
  GenerateRectangularPrism(Vector3D(size, size, size), Matrix::Identity(), color);
}

void Object::GenerateTetra(float size) {
  std::vector<Vertex> vertices;
  vertices.reserve(4);
  float s2 = size / sqrtf(2.0f);
  vertices.emplace_back(size, 0, -s2, 1.0f);
  vertices.emplace_back(-size, 0, -s2, 1.0f);
  vertices.emplace_back(0, size, s2, 1.0f);
  vertices.emplace_back(0, -size, s2, 1.0f);
  std::vector<uint32_t> indices{
      0, 1, 2, // p1,p2,p3
      1, 2, 3, // p2,p3,p4
      2, 3, 0, // p3,p4,p1
      0, 1, 3  // p1,p2,p4
  };
  AddMesh(vertices, indices, COLORED, nullptr, 0, 0, 1.0f, 1.0f, 1.0f);
}

void Object::GenerateFloor(float length, float depth) {
  // Build a textured quad at y=depth, spanning [-length,length] in X and Z
  std::vector<Vertex> vertices;
  vertices.reserve(4);
  vertices.emplace_back(-length, depth, -length, 1.0f, 0.0f, 1.0f);
  vertices.emplace_back(-length, depth, +length, 1.0f, 0.0f, 0.0f);
  vertices.emplace_back(+length, depth, +length, 1.0f, 1.0f, 0.0f);
  vertices.emplace_back(+length, depth, -length, 1.0f, 1.0f, 1.0f);
  std::vector<uint32_t> indices{0, 1, 2, 0, 2, 3};
  AddMesh(vertices, indices, (tex && texWidth > 0 && texHeight > 0) ? TEXTURED : COLORED, tex,
          texWidth, texHeight, 1.0f, 1.0f, 1.0f);
  rx = length * 0.5f;
  ry = 0.0f;
  rz = length * 0.5f;
}

// Incomplete...
void Object::GenerateCeiling(float length, float depth) {
  // Build a textured quad at y=depth
  std::vector<Vertex> vertices;
  vertices.reserve(4);
  vertices.emplace_back(-length, depth, -length, 1.0f, 0.0f, 1.0f);
  vertices.emplace_back(-length, depth, +length, 1.0f, 0.0f, 0.0f);
  vertices.emplace_back(+length, depth, +length, 1.0f, 1.0f, 0.0f);
  vertices.emplace_back(+length, depth, -length, 1.0f, 1.0f, 1.0f);
  std::vector<uint32_t> indices{0, 1, 2, 0, 2, 3};
  AddMesh(vertices, indices, (tex && texWidth > 0 && texHeight > 0) ? TEXTURED : COLORED, tex,
          texWidth, texHeight, 1.0f, 1.0f, 1.0f);
  rx = length * 0.5f;
  ry = 0.0f;
  rz = length * 0.5f;
}

// Generates wall
// Wall types: 0 = front: faces the player init
///////////// 1 = left: the left of player init
///////////// 2 = right: to the right of player init
///////////// 3 = back: behind player init
void Object::GenerateWall(size_t type, float length, float depth) {
  // Build a vertical textured quad centered at y=depth
  std::vector<Vertex> vertices;
  vertices.reserve(4);
  if (type == 0) { // front (+Z)
    vertices.emplace_back(-length, depth - length, +length, 1.0f, 0.0f, 1.0f);
    vertices.emplace_back(-length, depth + length, +length, 1.0f, 0.0f, 0.0f);
    vertices.emplace_back(+length, depth + length, +length, 1.0f, 1.0f, 0.0f);
    vertices.emplace_back(+length, depth - length, +length, 1.0f, 1.0f, 1.0f);
  } else if (type == 3) { // back (-Z)
    vertices.emplace_back(+length, depth - length, -length, 1.0f, 0.0f, 1.0f);
    vertices.emplace_back(+length, depth + length, -length, 1.0f, 0.0f, 0.0f);
    vertices.emplace_back(-length, depth + length, -length, 1.0f, 1.0f, 0.0f);
    vertices.emplace_back(-length, depth - length, -length, 1.0f, 1.0f, 1.0f);
  } else if (type == 1) { // left (-X)
    vertices.emplace_back(-length, depth - length, -length, 1.0f, 0.0f, 1.0f);
    vertices.emplace_back(-length, depth + length, -length, 1.0f, 0.0f, 0.0f);
    vertices.emplace_back(-length, depth + length, +length, 1.0f, 1.0f, 0.0f);
    vertices.emplace_back(-length, depth - length, +length, 1.0f, 1.0f, 1.0f);
  } else if (type == 2) { // right (+X)
    vertices.emplace_back(+length, depth - length, +length, 1.0f, 0.0f, 1.0f);
    vertices.emplace_back(+length, depth + length, +length, 1.0f, 0.0f, 0.0f);
    vertices.emplace_back(+length, depth + length, -length, 1.0f, 1.0f, 0.0f);
    vertices.emplace_back(+length, depth - length, -length, 1.0f, 1.0f, 1.0f);
  }
  std::vector<uint32_t> indices{0, 1, 2, 0, 2, 3};
  AddMesh(vertices, indices, (tex && texWidth > 0 && texHeight > 0) ? TEXTURED : COLORED, tex,
          texWidth, texHeight, 1.0f, 1.0f, 1.0f);
  rx = length * 0.5f;
  ry = length * 0.5f;
  rz = length * 0.5f;
}

void Object::GenerateAxes(float length, float thickness) {
  // Use rectangular prisms aligned with axes, centered at origin
  GenerateRectangularPrism(Vector3D(length / 2, thickness, thickness),
                           Matrix::Translation(Point3D(length / 2, 0, 0)), Vector3D(1, 0, 0));
  GenerateRectangularPrism(Vector3D(thickness, length / 2, thickness),
                           Matrix::Translation(Point3D(0, length / 2, 0)), Vector3D(0, 1, 0));
  GenerateRectangularPrism(Vector3D(thickness, thickness, length / 2),
                           Matrix::Translation(Point3D(0, 0, length / 2)), Vector3D(0, 0, 1));
  // negative axis
  GenerateRectangularPrism(Vector3D(length / 2, thickness, thickness),
                           Matrix::Translation(Point3D(-length / 2, 0, 0)), Vector3D(0.35, 0, 0));
  GenerateRectangularPrism(Vector3D(thickness, length / 2, thickness),
                           Matrix::Translation(Point3D(0, -length / 2, 0)), Vector3D(0, 0.35, 0));
  GenerateRectangularPrism(Vector3D(thickness, thickness, length / 2),
                           Matrix::Translation(Point3D(0, 0, -length / 2)), Vector3D(0, 0, 0.35));

  // for all the meshes, set the render type to wireframe
  for (auto &m : meshes) {
    m.rType = WIREFRAME;
  }
}

void Object::GenerateRectangularPrism(const Vector3D &halfSize, const Matrix &transform,
                                      const Vector3D &color) {
  const float x0 = -halfSize.x, x1 = halfSize.x;
  const float y0 = -halfSize.y, y1 = halfSize.y;
  const float z0 = -halfSize.z, z1 = halfSize.z;

  // 8 unique corners
  std::vector<Vertex> vertices;
  vertices.reserve(8);
  auto make_v = [&](float x, float y, float z) {
    Vertex v(x, y, z, 1.0f);
    v.SetColor(color.x, color.y, color.z);
    v.Transform(transform);
    return v;
  };
  // Index mapping
  // 0: (x0,y0,z0)  1: (x0,y0,z1)  2: (x0,y1,z0)  3: (x0,y1,z1)
  // 4: (x1,y0,z0)  5: (x1,y0,z1)  6: (x1,y1,z0)  7: (x1,y1,z1)
  vertices.emplace_back(make_v(x0, y0, z0)); // 0
  vertices.emplace_back(make_v(x0, y0, z1)); // 1
  vertices.emplace_back(make_v(x0, y1, z0)); // 2
  vertices.emplace_back(make_v(x0, y1, z1)); // 3
  vertices.emplace_back(make_v(x1, y0, z0)); // 4
  vertices.emplace_back(make_v(x1, y0, z1)); // 5
  vertices.emplace_back(make_v(x1, y1, z0)); // 6
  vertices.emplace_back(make_v(x1, y1, z1)); // 7

  // 12 triangles (two per face), shared vertices

  // clang-format off
  std::vector<uint32_t> indices = {
      // +X face (x = x1)
      5, 7, 6, 5, 6, 4,
      // +Y face (y = y1)
      3, 7, 6, 3, 6, 2,
      // +Z face (z = z1)
      1, 3, 7, 1, 7, 5,
      // -X face (x = x0)
      0, 2, 3, 0, 3, 1,
      // -Y face (y = y0)
      0, 1, 5, 0, 5, 4,
      // -Z face (z = z0)
      4, 6, 2, 4, 2, 0,
  };
  // clang-format on
  AddMesh(vertices, indices, COLORED, nullptr, 0, 0, color.x, color.y, color.z);
}

void Object::GenerateRectangularPrism(const Vector3D &halfSize, const Matrix &transform) {
  // Generate a rectangular prism where the faces are textured with the current
  // texture
  const float x0 = -halfSize.x, x1 = halfSize.x;
  const float y0 = -halfSize.y, y1 = halfSize.y;
  const float z0 = -halfSize.z, z1 = halfSize.z;
  // Since this is textured, we have to use 4 vertices for each face, instead of
  // sharing the vertices between faces

  // 24 unique vertices
  std::vector<Vertex> vertices;
  vertices.reserve(24);
  auto make_v = [&](float x, float y, float z, float u, float v) {
    Vertex vtx(x, y, z, 1.0f, u, v);
    vtx.Transform(transform);
    return vtx;
  };
  // Index mapping
  // Face 0 (+X): 0:(x1,y0,z0)  1:(x1,y0,z1)  2:(x1,y1,z0)  3:(x1,y1,z1)
  // Face 1 (+Y): 4:(x0,y1,z0)  5:(x0,y1,z1)  6:(x1,y1,z0)  7:(x1,y1,z1)
  // Face 2 (+Z): 8:(x0,y0,z1)  9:(x0,y1,z1) 10:(x1,y0,z1) 11:(x1,y1,z1)
  // Face 3 (-X):12:(x0,y0,z0) 13:(x0,y0,z1) 14:(x0,y1,z0) 15:(x0,y1,z1)
  // Face 4 (-Y):16:(x0,y0,z0) 17:(x0,y0,z1) 18:(x1,y0,z0) 19:(x1,y0,z1)
  // Face 5 (-Z):20:(x0,y0,z0) 21:(x0,y1,z0) 22:(x1,y0,z0) 23:(x1,y1,z0)

  // +x
  vertices.emplace_back(make_v(x1, y0, z0, 1.0f, 1.0f)); // 0
  vertices.emplace_back(make_v(x1, y0, z1, 0.0f, 1.0f)); // 1
  vertices.emplace_back(make_v(x1, y1, z0, 1.0f, 0.0f)); // 2
  vertices.emplace_back(make_v(x1, y1, z1, 0.0f, 0.0f)); // 3
  // +y
  vertices.emplace_back(make_v(x0, y1, z0, 1.0f, 1.0f)); // 4
  vertices.emplace_back(make_v(x0, y1, z1, 0.0f, 1.0f)); // 5
  vertices.emplace_back(make_v(x1, y1, z0, 1.0f, 0.0f)); // 6
  vertices.emplace_back(make_v(x1, y1, z1, 0.0f, 0.0f)); // 7
  // +z
  vertices.emplace_back(make_v(x0, y0, z1, 0.0f, 1.0f)); // 8
  vertices.emplace_back(make_v(x0, y1, z1, 0.0f, 0.0f)); // 9
  vertices.emplace_back(make_v(x1, y0, z1, 1.0f, 1.0f)); // 10
  vertices.emplace_back(make_v(x1, y1, z1, 1.0f, 0.0f)); // 11
  // -x
  vertices.emplace_back(make_v(x0, y0, z0, 1.0f, 1.0f)); // 12
  vertices.emplace_back(make_v(x0, y0, z1, 0.0f, 1.0f)); // 13
  vertices.emplace_back(make_v(x0, y1, z0, 1.0f, 0.0f)); // 14
  vertices.emplace_back(make_v(x0, y1, z1, 0.0f, 0.0f)); // 15
  // -y
  vertices.emplace_back(make_v(x0, y0, z0, 0.0f, 1.0f)); // 16
  vertices.emplace_back(make_v(x0, y0, z1, 1.0f, 1.0f)); // 17
  vertices.emplace_back(make_v(x1, y0, z0, 0.0f, 1.0f)); // 18
  vertices.emplace_back(make_v(x1, y0, z1, 1.0f, 1.0f)); // 19
  // -z
  vertices.emplace_back(make_v(x0, y0, z0, 0.0f, 1.0f)); // 20
  vertices.emplace_back(make_v(x0, y1, z0, 0.0f, 0.0f)); // 21
  vertices.emplace_back(make_v(x1, y0, z0, 1.0f, 1.0f)); // 22
  vertices.emplace_back(make_v(x1, y1, z0, 1.0f, 0.0f)); // 23

  // 12 triangles (two per face)
  // clang-format off
  std::vector<uint32_t> indices = {
    // +X face
    3, 1, 0, 2, 3, 0,
    // +Y face
    4, 5, 7, 4, 7, 6,
    // +Z face
    11, 9, 8, 10, 11, 8,
    // -X face
    12, 13, 15, 12, 15, 14,
    // -Y face
    19, 17, 16, 18, 19, 16,
    // -Z face
    20, 21, 23, 20, 23, 22
  };
  // clang-format on
  AddMesh(vertices, indices, (tex && texWidth > 0 && texHeight > 0) ? TEXTURED : COLORED, tex,
          texWidth, texHeight, 1.0f, 1.0f, 1.0f);
}

void Object::GenerateShot(const Matrix &transform) {
  std::vector<Vertex> vertices;
  vertices.reserve(3);
  vertices.emplace_back(0, 0, 4.0f);
  vertices.emplace_back(0, 2, -2.0f);
  vertices.emplace_back(0, -2, -2);
  std::vector<uint32_t> indices{0, 1, 2};
  AddMesh(vertices, indices, COLORED, tex, texWidth, texHeight, 1.0f, 1.0f, 1.0f);

  meshTransform = transform;

  rx = 0;
  ry = 0;
  rz = 0;

  RotateToHeading();
}

void Object::GenerateShot(const Vector3D &pos, float theta_, float phi_) {
  theta = theta_;
  phi = phi_;
  position = pos;
  GenerateShot(Matrix::Identity());
}

void Object::GeneratePlayer(const Matrix &transform, const unsigned short *texture,
                            const int texWid, const int texHgt) {
  tex = texture;
  texWidth = texWid;
  texHeight = texHgt;
  GenerateCube();
  meshTransform = transform;
  SetRenderType(TEXTURED);
  RotateToHeading();
}

void Object::GeneratePlayer(const Vector3D &pos, float theta_, float phi_,
                            const unsigned short *texture, const int texWid, const int texHgt) {
  theta = theta_;
  phi = phi_;
  position = pos;
  GeneratePlayer(Matrix::Identity(), texture, texWid, texHgt);
}

bool Object::Update(int time) { return true; }

bool Object::SetVelocity(const Vector3D &vector) {
  velocity = vector;
  return true;
}

bool Object::SetPosition(const Point3D &pos) {
  position = pos;
  return true;
}

Point3D Object::GetPosition(void) const { return position; }

bool Object::SetBoudingEllipsoid(float x, float y, float z) {
  rx = x;
  ry = y;
  rz = z;
  return true;
}

float Object::GetRadiusX(void) const { return rx; }

float Object::GetRadiusY(void) const { return ry; }

float Object::GetRadiusZ(void) const { return rz; }

bool Object::SetRenderType(RenderType rt) {
  for (auto &m : meshes) {
    m.rType = rt;
  }
  return true;
}

void Object::AppendDrawItems(const Matrix &view, const Matrix &proj, const Matrix &viewport,
                             std::vector<Vertex> &outVertices, std::vector<uint32_t> &outIndices,
                             std::vector<DrawView> &outDraws) const {
  struct ClipVert {
    float cx, cy, cz, cw; // clip-space
    Vertex attr;          // attributes in pre-divide space (ex,ey,ez,u,v,r,g,b)
  };

  auto make_clip = [&](const Vertex &vin) -> ClipVert {
    Vertex v = vin;
    v.Transform(meshTransform);
    v.Translate(Vector3D(position.x, position.y, position.z));
    v.TransformToCamera(view);
    v.TransformToPerspective(proj);
    ClipVert cv;
    cv.cx = v.x;
    cv.cy = v.y;
    cv.cz = v.z;
    cv.cw = v.w;
    Vertex attr = v;
    attr.HomogeneousDivide(); // store post-divided attributes (ex,ey,ez,u,v,r,g,b, hw=1/w')
    cv.attr = attr;
    return cv;
  };

  auto interp_clip = [&](const ClipVert &S, const ClipVert &E, float t) -> ClipVert {
    ClipVert I;
    I.cx = S.cx + t * (E.cx - S.cx);
    I.cy = S.cy + t * (E.cy - S.cy);
    I.cz = S.cz + t * (E.cz - S.cz);
    I.cw = S.cw + t * (E.cw - S.cw);
    // Projective-correct interpolation of post-divided attributes:
    // attr' = ((attrS * wS) * (1-t) + (attrE * wE) * t) / wN
    const float wS = S.cw;
    const float wE = E.cw;
    const float wN = I.cw;
    const float oneMinusT = 1.0f - t;
    Vertex A;
    auto interp_chan = [&](float s, float e) -> float {
      return (oneMinusT * (s * wS) + t * (e * wE)) /
             (std::fabs(wN) > 1e-12f ? wN : (wN >= 0 ? 1e-12f : -1e-12f));
    };
    A.ex = interp_chan(S.attr.ex, E.attr.ex);
    A.ey = interp_chan(S.attr.ey, E.attr.ey);
    A.ez = interp_chan(S.attr.ez, E.attr.ez);
    A.u = interp_chan(S.attr.u, E.attr.u);
    A.v = interp_chan(S.attr.v, E.attr.v);
    A.r = interp_chan(S.attr.r, E.attr.r);
    A.g = interp_chan(S.attr.g, E.attr.g);
    A.b = interp_chan(S.attr.b, E.attr.b);
    A.hw = (std::fabs(wN) > 1e-12f) ? (1.0f / wN) : ((wN >= 0 ? 1.0f : -1.0f) * 1e6f);
    I.attr = A;
    return I;
  };

  auto intersect_plane_t = [&](const ClipVert &S, const ClipVert &E, int plane) -> float {
    // planes: 0: x=-w, 1: x=+w, 2: y=-w, 3: y=+w, 4: z=0, 5: z=w
    float dx = E.cx - S.cx, dy = E.cy - S.cy, dz = E.cz - S.cz, dw = E.cw - S.cw;
    float num = 0.0f, den = 1.0f;
    switch (plane) {
    case 0:
      num = -S.cw - S.cx;
      den = dx + dw;
      break; // x = -w
    case 1:
      num = S.cw - S.cx;
      den = dx - dw;
      break; // x = +w
    case 2:
      num = -S.cw - S.cy;
      den = dy + dw;
      break; // y = -w
    case 3:
      num = S.cw - S.cy;
      den = dy - dw;
      break; // y = +w
    case 4:
      num = -S.cz;
      den = dz;
      break; // z = 0
    case 5:
      num = S.cw - S.cz;
      den = dz - dw;
      break; // z = w
    }
    return (std::fabs(den) > 1e-12f) ? (num / den) : 0.0f;
  };

  auto inside_plane = [&](const ClipVert &V, int plane) -> bool {
    switch (plane) {
    case 0:
      return V.cx >= -V.cw; // left
    case 1:
      return V.cx <= V.cw; // right
    case 2:
      return V.cy >= -V.cw; // bottom
    case 3:
      return V.cy <= V.cw; // top
    case 4:
      return V.cz >= 0.0f; // near
    case 5:
      return V.cz <= V.cw; // far
    }
    return true;
  };

  auto clip_against_plane = [&](const std::vector<ClipVert> &in, int plane) {
    std::vector<ClipVert> out;
    if (in.empty())
      return out;
    ClipVert S = in.back();
    bool S_in = inside_plane(S, plane);
    for (const ClipVert &E : in) {
      bool E_in = inside_plane(E, plane);
      if (E_in) {
        if (S_in) {
          out.push_back(E);
        } else {
          float t = std::clamp(intersect_plane_t(S, E, plane), 0.0f, 1.0f);
          out.push_back(interp_clip(S, E, t));
          out.push_back(E);
        }
      } else if (S_in) {
        float t = std::clamp(intersect_plane_t(S, E, plane), 0.0f, 1.0f);
        out.push_back(interp_clip(S, E, t));
      }
      S = E;
      S_in = E_in;
    }
    return out;
  };

  for (const auto &mesh : meshes) {
    const size_t meshBaseVertex = outVertices.size();
    const size_t meshBaseIndex = outIndices.size();

    // Process each triangle, clip in homogeneous clip space, then emit post-divide vertices
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
      const Vertex &va0 = mesh.vertices[mesh.indices[i + 0]];
      const Vertex &va1 = mesh.vertices[mesh.indices[i + 1]];
      const Vertex &va2 = mesh.vertices[mesh.indices[i + 2]];

      std::vector<ClipVert> poly;
      poly.reserve(8);
      poly.push_back(make_clip(va0));
      poly.push_back(make_clip(va1));
      poly.push_back(make_clip(va2));

      // Clip against all 6 planes (order chosen to reduce numerical issues on wide triangles)
      static const int planeOrder[6] = {4, 0, 1, 2, 3, 5}; // near, left, right, bottom, top, far
      for (int idx = 0; idx < 6; ++idx) {
        int plane = planeOrder[idx];
        poly = clip_against_plane(poly, plane);
        if (poly.size() < 3)
          break;
      }
      if (poly.size() < 3)
        continue;

      // Convert to pixel-space vertices and append; triangulate fan
      const size_t triFanBase = outVertices.size();
      for (auto &cv : poly) {
        Vertex out = cv.attr; // holds post-divide attributes already
        // Set NDC position from clip and then to pixel via viewport
        float invw = (std::fabs(cv.cw) > 1e-12f) ? (1.0f / cv.cw) : 0.0f;
        float ndcx = cv.cx * invw;
        float ndcy = cv.cy * invw;
        float ndcz = cv.cz * invw;
        out.x = ndcx * (float)SIZE_X * 0.5f + (float)SIZE_X * 0.5f;
        out.y = ndcy * (float)SIZE_Y * 0.5f + (float)SIZE_Y * 0.5f;
        out.z = ndcz;
        out.w = 1.0f;
        outVertices.push_back(out);
      }
      const uint32_t base = static_cast<uint32_t>(triFanBase - meshBaseVertex);
      for (size_t k = 1; k + 1 < poly.size(); ++k) {
        outIndices.push_back(base + 0);
        outIndices.push_back(base + static_cast<uint32_t>(k));
        outIndices.push_back(base + static_cast<uint32_t>(k + 1));
      }
    }

    // Emit one draw-view per mesh, covering all triangles we appended for it
    DrawView d;
    d.baseVertex = meshBaseVertex;
    d.baseIndex = meshBaseIndex;
    d.indexCount = outIndices.size() - meshBaseIndex;
    d.rType = mesh.rType;
    d.texture = mesh.texture;
    d.texwidth = mesh.texwidth;
    d.texheight = mesh.texheight;
    d.r = mesh.r;
    d.g = mesh.g;
    d.b = mesh.b;
    outDraws.push_back(d);
  }
}

bool Object::GetLocalBounds(Point3D &outMin, Point3D &outMax) const {
  bool initialized = false;
  Point3D mn, mx;
  // Consider indexed meshes
  for (const auto &m : meshes) {
    for (const auto &v : m.vertices) {
      if (!initialized) {
        mn = mx = Point3D(v.x, v.y, v.z);
        initialized = true;
      } else {
        if (v.x < mn.x)
          mn.x = v.x;
        if (v.y < mn.y)
          mn.y = v.y;
        if (v.z < mn.z)
          mn.z = v.z;
        if (v.x > mx.x)
          mx.x = v.x;
        if (v.y > mx.y)
          mx.y = v.y;
        if (v.z > mx.z)
          mx.z = v.z;
      }
    }
  }
  if (!initialized)
    return false;
  outMin = mn;
  outMax = mx;
  return true;
}

bool Object::GetWorldBounds(Point3D &outMin, Point3D &outMax) const {
  bool initialized = false;
  Point3D mn, mx;

  // Indexed meshes: transform by meshTransform then add translation
  for (const auto &mesh : meshes) {
    for (const auto &vin : mesh.vertices) {
      Vertex v = vin;
      v.Transform(meshTransform);
      Point3D wp(v.x + position.x, v.y + position.y, v.z + position.z);
      if (!initialized) {
        mn = mx = wp;
        initialized = true;
      } else {
        if (wp.x < mn.x)
          mn.x = wp.x;
        if (wp.y < mn.y)
          mn.y = wp.y;
        if (wp.z < mn.z)
          mn.z = wp.z;
        if (wp.x > mx.x)
          mx.x = wp.x;
        if (wp.y > mx.y)
          mx.y = wp.y;
        if (wp.z > mx.z)
          mx.z = wp.z;
      }
    }
  }

  if (!initialized)
    return false;
  outMin = mn;
  outMax = mx;
  return true;
}

void Object::AddMesh(const std::vector<Vertex> &vertices, const std::vector<uint32_t> &indices,
                     RenderType rt, const unsigned short *texPtr, int texW, int texH, float cr,
                     float cg, float cb) {
  Mesh m;
  m.vertices = vertices;
  m.indices = indices;
  m.rType = rt;
  m.texture = texPtr;
  m.texwidth = texW;
  m.texheight = texH;
  m.r = cr;
  m.g = cg;
  m.b = cb;
  meshes.push_back(std::move(m));
}

void Object::RegisterOwnedTexture(unsigned short *texPtr) {
  if (texPtr)
    ownedTextures.push_back(texPtr);
}

void Object::ReleaseOwnedTextures() {
  for (auto *p : ownedTextures) {
    if (p) {
      heap_caps_free(p);
    }
  }
  ownedTextures.clear();
}

void Object::projectileInit(const Vector3D &head, const Vector3D &pos) {
  // may have to create overload this to take a vector based
  // on where the mouse clicks
  heading = head;
  position = pos;
  GenerateCube(1);
}

bool Object::CollidesWith(const Object &b) const {
  // Broad-phase: AABB overlap in world space
  Point3D aMin, aMax, bMin, bMax;
  if (!GetWorldBounds(aMin, aMax) || !b.GetWorldBounds(bMin, bMax))
    return false;
  bool overlap = !(aMax.x < bMin.x || aMin.x > bMax.x || aMax.y < bMin.y || aMin.y > bMax.y ||
                   aMax.z < bMin.z || aMin.z > bMax.z);
  if (!overlap)
    return false;

  // TODO: narrow phase collision between the actual meshes?
  return false;
}
