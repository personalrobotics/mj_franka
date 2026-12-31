// Throwaway prototype for #220 (docs/design/model_identity.md): not part of the library.
//
// For each model file (.xml or .mjb) prints the current model_id (FNV-1a 64 over the
// mj_saveModel bytes, as src/model.cpp computes it) and the proposed one (FNV-1a 64 over every
// mjModel size and array that MuJoCo's X-macros list, except the asset paths, and over the
// option, visual and statistic structs field by field). With --save DIR, also writes each model
// as DIR/<index>.mjb for a round trip.
//
//   c++ -std=c++20 -O2 -I<mujoco>/include bench/i220_identity_proto.cpp -L<mujoco> -lmujoco.4.2.0 \
//       -Wl,-rpath,<mujoco> -o i220_identity_proto
//   i220_identity_proto [--save DIR] model.xml|model.mjb ...
#include <mujoco/mujoco.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Fnv {
  std::uint64_t h = 1469598103934665603ull;
  void bytes(const void *p, size_t n) {
    const auto *c = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ c[i]) * 1099511628211ull;
  }
  template <class T>
  void value(const T &v) { bytes(&v, sizeof v); }
  void text(const char *s) {
    size_t n = std::strlen(s);
    value(n);
    bytes(s, n);
  }
};

std::uint64_t current_id(const mjModel *m) {
  std::vector<unsigned char> buf(mj_sizeModel(m));
  mj_saveModel(m, nullptr, buf.data(), static_cast<int>(buf.size()));
  Fnv f;
  f.bytes(buf.data(), buf.size());
  return f.h;
}

bool excluded(const char *name) {
  static const char *const kPath[] = {"npaths",     "nbuffer",        "paths",
                                      "mesh_pathadr", "skin_pathadr", "hfield_pathadr",
                                      "tex_pathadr",  "tex_contenttypeadr"};
  for (const char *p : kPath)
    if (std::strcmp(p, name) == 0) return true;
  return false;
}

std::uint64_t proposed_id(const mjModel *m) {
  Fnv f;
  f.text("mj_franka model identity 2");
  f.value(sizeof(mjtNum));
#define X(n) \
  if (!excluded(#n)) f.value(m->n);
  MJMODEL_SIZES
#undef X
#define X(type, name, n) f.value(m->opt.name);
#define XVEC(type, name, n) f.bytes(m->opt.name, sizeof(type) * (n));
  MJOPTION_FIELDS
#undef X
#undef XVEC
#define X(name, n) f.value(m->stat.name);
#define XVEC(name, n) f.bytes(m->stat.name, sizeof(mjtNum) * (n));
  MJSTATISTIC_FIELDS
#undef X
#undef XVEC
#define X(type, name, n) f.value(m->vis.global.name);
  MJVISUAL_GLOBAL_FIELDS
#undef X
#define X(type, name, n) f.value(m->vis.quality.name);
  MJVISUAL_QUALITY_FIELDS
#undef X
#define X(type, name, n) f.value(m->vis.headlight.name);
#define XVEC(type, name, n) f.bytes(m->vis.headlight.name, sizeof(type) * (n));
  MJVISUAL_HEADLIGHT_FIELDS
#undef X
#undef XVEC
#define X(type, name, n) f.value(m->vis.map.name);
  MJVISUAL_MAP_FIELDS
#undef X
#define X(type, name, n) f.value(m->vis.scale.name);
  MJVISUAL_SCALE_FIELDS
#undef X
#define XVEC(type, name, n) f.bytes(m->vis.rgba.name, sizeof(type) * (n));
  MJVISUAL_RGBA_FIELDS
#undef XVEC
  // A texture's content type is a string in the paths buffer: hash the string, not its offset.
  for (int i = 0; i < m->ntex; ++i)
    f.text(m->tex_contenttypeadr[i] >= 0 ? m->paths + m->tex_contenttypeadr[i] : "");
  MJMODEL_POINTERS_PREAMBLE(m)
#define X(type, name, nr, nc)                                                        \
  if (!excluded(#name))                                                              \
    f.bytes(m->name, sizeof(type) * static_cast<size_t>(m->nr) * static_cast<size_t>(nc));
  MJMODEL_POINTERS
#undef X
  return f.h;
}

}  // namespace

int main(int argc, char **argv) {
  const char *save = nullptr;
  int first = 1;
  if (argc > 2 && std::strcmp(argv[1], "--save") == 0) save = argv[2], first = 3;
  char err[1000] = "";
  for (int i = first; i < argc; ++i) {
    std::string file = argv[i];
    bool mjb = file.size() > 4 && file.substr(file.size() - 4) == ".mjb";
    mjModel *m = mjb ? mj_loadModel(file.c_str(), nullptr)
                     : mj_loadXML(file.c_str(), nullptr, err, sizeof err);
    if (!m) {
      std::fprintf(stderr, "%s: %s\n", file.c_str(), err);
      return 1;
    }
    std::printf("%016llx %016llx %lld %s\n", (unsigned long long)current_id(m),
                (unsigned long long)proposed_id(m), (long long)m->npaths, file.c_str());
    if (save) mj_saveModel(m, (std::string(save) + "/" + std::to_string(i - first) + ".mjb").c_str(),
                           nullptr, 0);
    mj_deleteModel(m);
  }
  return 0;
}
