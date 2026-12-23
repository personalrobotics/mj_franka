// embed_bench's main (bench/pygap/CMakeLists.txt): with MJF_EMBED set, start an interpreter and
// import the comma-separated modules it names (empty: start only), release the GIL as the binding
// does during a rollout, then run bench/rollout_bench.cpp unchanged.
#include <Python.h>

#include <cstdlib>
#include <string>

int frozen_main(int argc, char **argv);

int main(int argc, char **argv) {
  if (const char *mods = std::getenv("MJF_EMBED")) {
    Py_InitializeEx(0);
    std::string code, m, all = mods;
    for (size_t i = 0; i <= all.size(); ++i)
      if (i == all.size() || all[i] == ',') {
        if (!m.empty()) code += "import " + m + "\n";
        m.clear();
      } else {
        m += all[i];
      }
    if (PyRun_SimpleString(code.c_str())) return 1;
    PyEval_SaveThread();
  }
  return frozen_main(argc, argv);
}
