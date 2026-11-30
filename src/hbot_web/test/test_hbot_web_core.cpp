#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include "hbot_web/map_store.hpp"
#include "hbot_web/teleop_watchdog.hpp"
#include "hbot_web/types.hpp"
#include "hbot_web/ws_server.hpp"

using namespace hbot_web;
using ms = std::chrono::milliseconds;

TEST(TeleopWatchdogTest, HeartbeatKeepsLeaseAliveAndTimeoutStopsRobot)
{
  TeleopWatchdog wd(ms(300), 1.0, 2.5, 3);
  const auto t0 = TeleopWatchdog::Clock::now();

  ASSERT_TRUE(wd.onTeleopCommand(1, 0.25, -0.5, t0));
  auto r1 = wd.tick(t0 + ms(100));
  EXPECT_TRUE(r1.should_publish);
  EXPECT_FALSE(r1.timeout_triggered);
  EXPECT_NEAR(r1.cmd.linear_x, 0.25, 1e-6);
  EXPECT_NEAR(r1.cmd.angular_z, -0.5, 1e-6);

  // Heartbeat refreshes deadline while joystick is held steady
  ASSERT_TRUE(wd.onHeartbeat(1, t0 + ms(200)));
  auto r2 = wd.tick(t0 + ms(450));
  EXPECT_TRUE(r2.should_publish);
  EXPECT_FALSE(r2.timeout_triggered);
  EXPECT_NEAR(r2.cmd.linear_x, 0.25, 1e-6);

  // Missing heartbeat past 300ms triggers immediate zero + timeout flag
  auto r3 = wd.tick(t0 + ms(550));
  EXPECT_TRUE(r3.should_publish);
  EXPECT_TRUE(r3.timeout_triggered);
  EXPECT_EQ(r3.timed_out_client, 1u);
  EXPECT_DOUBLE_EQ(r3.cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(r3.cmd.angular_z, 0.0);

  // Remaining braking burst ticks emit zero then go silent (yields twist_mux to Nav2)
  EXPECT_TRUE(wd.tick(t0 + ms(600)).should_publish);
  EXPECT_TRUE(wd.tick(t0 + ms(650)).should_publish);
  EXPECT_FALSE(wd.tick(t0 + ms(700)).should_publish);
}

TEST(TeleopWatchdogTest, SingleOwnerLeaseAndEstopOverride)
{
  TeleopWatchdog wd(ms(300), 0.5, 1.5, 2);
  const auto t0 = TeleopWatchdog::Clock::now();

  ASSERT_TRUE(wd.onTeleopCommand(10, 0.8, 0.0, t0));  // clamped to 0.5
  EXPECT_FALSE(wd.onTeleopCommand(20, -0.2, 0.0, t0 + ms(50)));

  auto r = wd.tick(t0 + ms(60));
  EXPECT_TRUE(r.should_publish);
  EXPECT_NEAR(r.cmd.linear_x, 0.5, 1e-6);

  // Any client can engage E-Stop -> overrides and continuously emits zero
  wd.setEstop(true, t0 + ms(70));
  EXPECT_FALSE(wd.onTeleopCommand(10, 0.2, 0.0, t0 + ms(80)));
  auto re = wd.tick(t0 + ms(90));
  EXPECT_TRUE(re.should_publish);
  EXPECT_DOUBLE_EQ(re.cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(re.cmd.angular_z, 0.0);

  // Disconnect of driving owner stops immediately
  wd.setEstop(false, t0 + ms(100));
  ASSERT_TRUE(wd.onTeleopCommand(20, 0.2, 0.4, t0 + ms(110)));
  ASSERT_TRUE(wd.onClientDisconnected(20, t0 + ms(120)));
  auto rd = wd.tick(t0 + ms(130));
  EXPECT_TRUE(rd.should_publish);
  EXPECT_DOUBLE_EQ(rd.cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(rd.cmd.angular_z, 0.0);
}

TEST(BinaryFramingTest, MapAndScanFramesHaveExactHeaderAndPayload)
{
  std::vector<int8_t> cells = {0, 100, -1, 0};
  auto mbin = buildMapBinaryFrame(2, 2, 0.05f, -1.0f, -2.0f, 0.5f, cells);
  ASSERT_EQ(mbin.size(), sizeof(MapFrameHeader) + 4);
  EXPECT_EQ(mbin[0], BIN_MAGIC_MAP);

  MapFrameHeader mhdr{};
  std::memcpy(&mhdr, mbin.data(), sizeof(MapFrameHeader));
  EXPECT_EQ(mhdr.width, 2u);
  EXPECT_EQ(mhdr.height, 2u);
  EXPECT_FLOAT_EQ(mhdr.resolution, 0.05f);
  EXPECT_FLOAT_EQ(mhdr.origin_x, -1.0f);
  EXPECT_FLOAT_EQ(mhdr.origin_y, -2.0f);
  EXPECT_EQ(static_cast<int8_t>(mbin[sizeof(MapFrameHeader) + 1]), 100);
  EXPECT_EQ(static_cast<int8_t>(mbin[sizeof(MapFrameHeader) + 2]), -1);

  std::vector<float> ranges = {0.5f, std::numeric_limits<float>::infinity(), 1.25f, std::nanf("")};
  auto sbin = buildScanBinaryFrame(-3.14f, 0.01f, 0.1f, 8.0f, ranges);
  ASSERT_EQ(sbin.size(), sizeof(ScanFrameHeader) + ranges.size() * sizeof(float));
  EXPECT_EQ(sbin[0], BIN_MAGIC_SCAN);

  ScanFrameHeader shdr{};
  std::memcpy(&shdr, sbin.data(), sizeof(ScanFrameHeader));
  EXPECT_EQ(shdr.count, 4u);
  const float * payload = reinterpret_cast<const float *>(sbin.data() + sizeof(ScanFrameHeader));
  EXPECT_FLOAT_EQ(payload[0], 0.5f);
  EXPECT_FLOAT_EQ(payload[1], 0.0f);
  EXPECT_FLOAT_EQ(payload[2], 1.25f);
  EXPECT_FLOAT_EQ(payload[3], 0.0f);
}

TEST(MapStoreTest, SqliteCrudWorks)
{
  namespace fs = std::filesystem;
  fs::path tmp = fs::temp_directory_path() / "hbot_web_mapstore_test";
  fs::remove_all(tmp);

  MapStore store(tmp.string());
  ASSERT_TRUE(store.init());

  const std::string y1 = (tmp / "office.yaml").string();
  const std::string p1 = (tmp / "office.pgm").string();
  std::ofstream(y1) << "image: office.pgm\n";
  std::ofstream(p1) << "P5\n";

  ASSERT_TRUE(store.saveMap("office", y1, p1));
  auto list = store.listMaps();
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0].name, "office");
  EXPECT_TRUE(list[0].is_active);

  auto rec = store.getMapById(list[0].id);
  ASSERT_TRUE(rec.has_value());
  EXPECT_EQ(rec->yaml_path, y1);

  ASSERT_TRUE(store.deleteMap(list[0].id));
  EXPECT_TRUE(store.listMaps().empty());
  EXPECT_FALSE(fs::exists(y1));

  fs::remove_all(tmp);
}

TEST(WsServerTest, ServesHttpHealthAndWebSocketRoundtrip)
{
  namespace fs = std::filesystem;
  namespace net = boost::asio;
  namespace beast = boost::beast;
  namespace http = beast::http;
  namespace websocket = beast::websocket;
  using tcp = net::ip::tcp;

  fs::path tmp_web = fs::temp_directory_path() / "hbot_web_http_test";
  fs::create_directories(tmp_web);
  std::ofstream(tmp_web / "manual.html") << "<h1>Manual</h1>";

  const uint16_t port = 18976;
  WsServer server("127.0.0.1", port, tmp_web.string(), 1);
  server.setTextMessageHandler([&server](ClientId id, const std::string & msg) {
    server.sendText(id, "echo:" + msg);
  });
  ASSERT_TRUE(server.start());

  // 1. Verify HTTP GET /manual
  {
    net::io_context ioc;
    tcp::resolver resolver(ioc);
    beast::tcp_stream stream(ioc);
    stream.connect(resolver.resolve("127.0.0.1", std::to_string(port)));

    http::request<http::string_body> req{http::verb::get, "/manual", 11};
    req.set(http::field::host, "127.0.0.1");
    http::write(stream, req);

    beast::flat_buffer buf;
    http::response<http::string_body> res;
    http::read(stream, buf, res);
    EXPECT_EQ(res.result(), http::status::ok);
    EXPECT_EQ(res.body(), "<h1>Manual</h1>");
  }

  // 2. Verify WebSocket upgrade & text roundtrip
  {
    net::io_context ioc;
    tcp::resolver resolver(ioc);
    websocket::stream<tcp::socket> ws(ioc);
    net::connect(ws.next_layer(), resolver.resolve("127.0.0.1", std::to_string(port)));
    ws.handshake("127.0.0.1", "/ws");

    ws.write(net::buffer(std::string("ping")));
    beast::flat_buffer buf;
    ws.read(buf);
    EXPECT_EQ(beast::buffers_to_string(buf.data()), "echo:ping");
    ws.close(websocket::close_code::normal);
  }

  server.stop();
  fs::remove_all(tmp_web);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
