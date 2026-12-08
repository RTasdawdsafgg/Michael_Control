#include "check.hpp"
#include "cli.hpp"
#include "monitor.hpp"
#include "ui.hpp"

#include <ftxui/dom/elements.hpp>
#include <ftxui/dom/node.hpp>
#include <ftxui/screen/screen.hpp>

#include <cmath>
#include <string>
#include <vector>

int main() {
  rs::Options opt;
  rs::MonitorState st;
  auto now = rs::Clock::now();
  st.on_response(1, 0.1523f, now, 12.0);
  st.on_read_error(2, now, 3.0);
  st.on_response(3, std::nanf(""), now, 1.0);
  st.on_response(5, 4.0f, now, 2.0);

  std::vector<uint8_t> ids{1, 2, 3, 4, 5};
  auto element = rs::render_view(ids, st.snapshot(ids), opt, now, now, "");
  auto screen = ftxui::Screen::Create(ftxui::Dimension::Fixed(80),
                                      ftxui::Dimension::Fixed(20));
  ftxui::Render(screen, element);
  const auto out = screen.ToString();
  CHECK(out.find("0.1523") != std::string::npos);
  CHECK(out.find("8.73") != std::string::npos);
  CHECK(out.find("online") != std::string::npos);
  CHECK(out.find("read error") != std::string::npos);
  CHECK(out.find("offline") != std::string::npos);
  CHECK(out.find("--") != std::string::npos);
  CHECK(out.find("-2.2832") != std::string::npos);
  CHECK(out.find("-130.82") != std::string::npos);
  return g_failures ? 1 : 0;
}
