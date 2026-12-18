// An external consumer of mj_franka_hardware built against libfranka 0.21.3 (issue #95, P1):
// find_package(mj_franka COMPONENTS hardware), linked and run with no robot and no server.
//
//   fr3_consumer <report.json>
//
// Declared before running:
//   linked     the libfranka this program links (Franka_VERSION from its CMake package) is 0.21.3.
//   panda      FrankaRobot("127.0.0.1", "panda", false) throws std::invalid_argument before
//              connecting, and its message names the version compiled into mj_franka_hardware,
//              which must equal the linked one, and the Panda's 0.9.2.
//   unknown    FrankaRobot("127.0.0.1", "ur5", false) throws std::invalid_argument naming "ur5".
//   fr3        FrankaRobot("127.0.0.1", "fr3", false), with nothing listening on the robot's
//              command port, passes the build check and fails in libfranka's connect: it throws
//              franka::NetworkException (no other exception).
// The report holds, per case, the exception type and message; it is byte-identical across runs
// on one host. Exits 1 if any check fails, after writing the report.
#include <franka/exception.h>

#include <cstdio>
#include <fstream>
#include <mj_franka/franka_io.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef MJF_LINKED_LIBFRANKA
#define MJF_LINKED_LIBFRANKA ""
#endif

namespace {

struct Case {
  std::string name, robot, thrown, message;
  bool pass = false;
};

std::string quoted(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (static_cast<unsigned char>(c) < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof buf, "\\u%04x", c);
      out += buf;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

Case attempt(const std::string &name, const std::string &robot) {
  Case c{name, robot};
  try {
    mj_franka::FrankaRobot r("127.0.0.1", robot, false);
    c.thrown = "none";
  } catch (const std::invalid_argument &e) {
    c.thrown = "std::invalid_argument", c.message = e.what();
  } catch (const franka::NetworkException &e) {
    c.thrown = "franka::NetworkException", c.message = e.what();
  } catch (const std::exception &e) {
    c.thrown = "other std::exception", c.message = e.what();
  }
  return c;
}

bool has(const std::string &s, const std::string &part) { return s.find(part) != std::string::npos; }

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: fr3_consumer <report.json>\n");
    return 2;
  }
  const std::string linked = MJF_LINKED_LIBFRANKA;
  std::vector<Case> cases;
  Case l{"linked", "", "", "libfranka " + linked};
  l.pass = linked == "0.21.3";
  cases.push_back(l);
  Case p = attempt("panda", "panda");
  p.pass = p.thrown == "std::invalid_argument" && has(p.message, "libfranka " + linked + ";") &&
           has(p.message, "needs libfranka 0.9.2");
  cases.push_back(p);
  Case u = attempt("unknown", "ur5");
  u.pass = u.thrown == "std::invalid_argument" && has(u.message, "\"ur5\"");
  cases.push_back(u);
  Case f = attempt("fr3", "fr3");
  f.pass = f.thrown == "franka::NetworkException";
  cases.push_back(f);

  bool all = true;
  std::string json = "{\n \"test\": \"fr3_consumer\",\n \"issue\": 95,\n \"cases\": [\n";
  for (size_t i = 0; i < cases.size(); ++i) {
    const Case &c = cases[i];
    all = all && c.pass;
    std::printf("%-8s %-4s %-26s %s\n", c.name.c_str(), c.pass ? "ok" : "FAIL", c.thrown.c_str(),
                c.message.c_str());
    json += "  {\"name\": " + quoted(c.name) + ", \"robot\": " + quoted(c.robot) +
            ", \"thrown\": " + quoted(c.thrown) + ", \"message\": " + quoted(c.message) +
            ", \"pass\": " + (c.pass ? "true" : "false") + "}" +
            (i + 1 < cases.size() ? ",\n" : "\n");
  }
  json += std::string(" ],\n \"pass\": ") + (all ? "true" : "false") + "\n}\n";
  std::ofstream(argv[1]) << json;
  std::printf("%s\n", all ? "PASS" : "FAIL");
  return all ? 0 : 1;
}
