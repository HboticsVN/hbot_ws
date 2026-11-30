#include "hbot_web/ws_server.hpp"

#include <algorithm>
#include <deque>
#include <fstream>
#include <iostream>
#include <sstream>

#include <boost/asio/dispatch.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/strand.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

namespace hbot_web {

namespace {

constexpr size_t kMaxSendQueueSize = 32;

std::string mimeType(const std::string & path)
{
  auto pos = path.rfind('.');
  if (pos == std::string::npos) {
    return "application/octet-stream";
  }
  std::string ext = path.substr(pos);
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  if (ext == ".html" || ext == ".htm") return "text/html; charset=utf-8";
  if (ext == ".css") return "text/css; charset=utf-8";
  if (ext == ".js") return "application/javascript; charset=utf-8";
  if (ext == ".json") return "application/json; charset=utf-8";
  if (ext == ".svg") return "image/svg+xml";
  if (ext == ".png") return "image/png";
  if (ext == ".ico") return "image/x-icon";
  if (ext == ".txt") return "text/plain; charset=utf-8";
  return "application/octet-stream";
}

bool readFileContents(const std::string & full_path, std::string & out)
{
  std::ifstream ifs(full_path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }
  std::ostringstream ss;
  ss << ifs.rdbuf();
  out = ss.str();
  return true;
}

std::string resolveStaticPath(const std::string & doc_root, const std::string & raw_target)
{
  // Strip query string
  std::string target = raw_target;
  auto qpos = target.find('?');
  if (qpos != std::string::npos) {
    target = target.substr(0, qpos);
  }

  // Reject path traversal
  if (target.empty() || target[0] != '/' || target.find("..") != std::string::npos) {
    return "";
  }

  // Clean URL routing for the 4 pages
  if (target == "/" || target == "/dashboard") {
    target = "/index.html";
  } else if (target == "/manual" || target == "/manual/" || target == "/drive") {
    target = "/manual.html";
  } else if (target == "/diagnostics" || target == "/diagnostics/" || target == "/sensors") {
    target = "/diagnostics.html";
  } else if (target == "/config" || target == "/config/" || target == "/setup" || target == "/setup/") {
    target = "/config.html";
  }

  std::string path = doc_root;
  if (!path.empty() && path.back() == '/') {
    path.pop_back();
  }
  path += target;
  return path;
}

struct OutgoingFrame {
  bool is_binary{false};
  std::shared_ptr<const std::string> text;
  std::shared_ptr<const std::vector<uint8_t>> binary;
};

}  // namespace

class WsSession : public std::enable_shared_from_this<WsSession> {
public:
  WsSession(
    tcp::socket && socket,
    WsServer & server,
    ClientId id)
  : ws_(std::move(socket)),
    server_(server),
    id_(id)
  {
  }

  template<class Body, class Allocator>
  void run(http::request<Body, http::basic_fields<Allocator>> req)
  {
    // Short idle timeout + keepalive pings so navigated-away / bfcache mobile tabs
    // never linger for 5 minutes holding ROS subscriptions open.
    websocket::stream_base::timeout opt{};
    opt.handshake_timeout = std::chrono::seconds(10);
    opt.idle_timeout = std::chrono::seconds(6);
    opt.keep_alive_pings = true;
    ws_.set_option(opt);
    ws_.set_option(websocket::stream_base::decorator(
      [](websocket::response_type & res) {
        res.set(http::field::server, "hbot_web_cpp/2.0");
      }));

    ws_.async_accept(
      req,
      beast::bind_front_handler(&WsSession::onAccept, shared_from_this()));
  }

  void setChannels(uint32_t mask)
  {
    channels_.store(mask, std::memory_order_relaxed);
  }

  uint32_t channels() const
  {
    return channels_.load(std::memory_order_relaxed);
  }

  void enqueue(OutgoingFrame frame)
  {
    net::post(
      ws_.get_executor(),
      [self = shared_from_this(), f = std::move(frame)]() mutable {
        self->onEnqueue(std::move(f));
      });
  }

  void close()
  {
    net::post(
      ws_.get_executor(),
      [self = shared_from_this()]() {
        beast::error_code ec;
        self->ws_.next_layer().socket().shutdown(tcp::socket::shutdown_both, ec);
        self->ws_.next_layer().socket().close(ec);
      });
  }

private:
  void onAccept(beast::error_code ec)
  {
    if (ec) {
      return;
    }
    server_.registerSession(id_, shared_from_this());
    doRead();
  }

  void doRead()
  {
    ws_.async_read(
      buffer_,
      beast::bind_front_handler(&WsSession::onRead, shared_from_this()));
  }

  void onRead(beast::error_code ec, std::size_t bytes_transferred)
  {
    (void)bytes_transferred;
    if (ec) {
      server_.unregisterSession(id_);
      return;
    }

    if (ws_.got_text()) {
      std::string msg = beast::buffers_to_string(buffer_.data());
      buffer_.consume(buffer_.size());
      server_.dispatchTextMessage(id_, msg);
    } else {
      buffer_.consume(buffer_.size());
    }

    doRead();
  }

  void onEnqueue(OutgoingFrame frame)
  {
    // Backpressure guard: drop oldest binary/droppable frame if client link is congested
    if (queue_.size() >= kMaxSendQueueSize) {
      if (frame.is_binary) {
        return;  // Drop new binary frame under congestion
      }
      // Prefer dropping an old binary frame first
      auto it = std::find_if(queue_.begin() + 1, queue_.end(),
        [](const OutgoingFrame & f) { return f.is_binary; });
      if (it != queue_.end()) {
        queue_.erase(it);
      } else if (queue_.size() > 1) {
        queue_.erase(queue_.begin() + 1);
      }
    }

    queue_.push_back(std::move(frame));
    if (queue_.size() == 1) {
      doWrite();
    }
  }

  void doWrite()
  {
    const auto & front = queue_.front();
    ws_.text(!front.is_binary);
    if (front.is_binary) {
      ws_.async_write(
        net::buffer(*front.binary),
        beast::bind_front_handler(&WsSession::onWrite, shared_from_this()));
    } else {
      ws_.async_write(
        net::buffer(*front.text),
        beast::bind_front_handler(&WsSession::onWrite, shared_from_this()));
    }
  }

  void onWrite(beast::error_code ec, std::size_t bytes_transferred)
  {
    (void)bytes_transferred;
    if (ec) {
      server_.unregisterSession(id_);
      return;
    }
    queue_.pop_front();
    if (!queue_.empty()) {
      doWrite();
    }
  }

  websocket::stream<beast::tcp_stream> ws_;
  WsServer & server_;
  ClientId id_;
  std::atomic<uint32_t> channels_{CH_BASIC};
  beast::flat_buffer buffer_;
  std::deque<OutgoingFrame> queue_;
};

class HttpSession : public std::enable_shared_from_this<HttpSession> {
public:
  HttpSession(
    tcp::socket && socket,
    WsServer & server,
    const std::string & doc_root,
    ClientId id)
  : stream_(std::move(socket)),
    server_(server),
    doc_root_(doc_root),
    id_(id)
  {
  }

  void run()
  {
    doRead();
  }

private:
  void doRead()
  {
    req_ = {};
    stream_.expires_after(std::chrono::seconds(30));
    http::async_read(
      stream_, buffer_, req_,
      beast::bind_front_handler(&HttpSession::onRead, shared_from_this()));
  }

  void onRead(beast::error_code ec, std::size_t bytes_transferred)
  {
    (void)bytes_transferred;
    if (ec == http::error::end_of_stream) {
      beast::error_code shutdown_ec;
      stream_.socket().shutdown(tcp::socket::shutdown_send, shutdown_ec);
      return;
    }
    if (ec) {
      return;
    }

    if (websocket::is_upgrade(req_)) {
      auto ws = std::make_shared<WsSession>(stream_.release_socket(), server_, id_);
      ws->run(std::move(req_));
      return;
    }

    handleHttpRequest();
  }

  void handleHttpRequest()
  {
    auto res = std::make_shared<http::response<http::string_body>>();
    res->version(req_.version());
    res->keep_alive(req_.keep_alive());
    res->set(http::field::server, "hbot_web_cpp/2.0");
    res->set(http::field::cache_control, "no-cache");

    if (req_.method() != http::verb::get && req_.method() != http::verb::head) {
      res->result(http::status::method_not_allowed);
      res->set(http::field::content_type, "text/plain");
      res->body() = "Method Not Allowed";
      res->prepare_payload();
      sendResponse(res);
      return;
    }

    std::string target(req_.target().data(), req_.target().size());

    // Simple health endpoint
    if (target == "/health") {
      res->result(http::status::ok);
      res->set(http::field::content_type, "application/json");
      res->body() = "{\"status\":\"ok\"}";
      res->prepare_payload();
      sendResponse(res);
      return;
    }

    std::string full_path = resolveStaticPath(doc_root_, target);
    std::string content;
    if (full_path.empty() || !readFileContents(full_path, content)) {
      res->result(http::status::not_found);
      res->set(http::field::content_type, "text/plain");
      res->body() = "Not Found";
      res->prepare_payload();
      sendResponse(res);
      return;
    }

    res->result(http::status::ok);
    res->set(http::field::content_type, mimeType(full_path));
    if (req_.method() == http::verb::get) {
      res->body() = std::move(content);
    }
    res->prepare_payload();
    sendResponse(res);
  }

  void sendResponse(std::shared_ptr<http::response<http::string_body>> res)
  {
    http::async_write(
      stream_, *res,
      [self = shared_from_this(), res](beast::error_code ec, std::size_t) {
        if (ec || !res->keep_alive()) {
          beast::error_code sec;
          self->stream_.socket().shutdown(tcp::socket::shutdown_send, sec);
          return;
        }
        self->doRead();
      });
  }

  beast::tcp_stream stream_;
  WsServer & server_;
  std::string doc_root_;
  ClientId id_;
  beast::flat_buffer buffer_;
  http::request<http::string_body> req_;
};

WsServer::WsServer(
  std::string host, uint16_t port, std::string doc_root, int io_threads)
: host_(std::move(host)),
  port_(port),
  doc_root_(std::move(doc_root)),
  io_threads_(std::max(1, io_threads)),
  ioc_(io_threads_)
{
}

WsServer::~WsServer()
{
  stop();
}

void WsServer::setTextMessageHandler(TextMessageHandler cb)
{
  on_text_ = std::move(cb);
}

void WsServer::setConnectHandler(ClientEventHandler cb)
{
  on_connect_ = std::move(cb);
}

void WsServer::setDisconnectHandler(ClientEventHandler cb)
{
  on_disconnect_ = std::move(cb);
}

bool WsServer::start()
{
  if (running_.exchange(true)) {
    return true;
  }

  beast::error_code ec;
  auto addr = net::ip::make_address(host_, ec);
  if (ec) {
    std::cerr << "[WsServer] Invalid bind address '" << host_ << "': " << ec.message() << std::endl;
    running_ = false;
    return false;
  }

  tcp::endpoint ep(addr, port_);
  acceptor_ = std::make_unique<tcp::acceptor>(ioc_);
  acceptor_->open(ep.protocol(), ec);
  if (ec) {
    std::cerr << "[WsServer] acceptor open failed: " << ec.message() << std::endl;
    running_ = false;
    return false;
  }

  acceptor_->set_option(net::socket_base::reuse_address(true), ec);
  acceptor_->bind(ep, ec);
  if (ec) {
    std::cerr << "[WsServer] bind " << host_ << ":" << port_ << " failed: " << ec.message() << std::endl;
    running_ = false;
    return false;
  }

  acceptor_->listen(net::socket_base::max_listen_connections, ec);
  if (ec) {
    std::cerr << "[WsServer] listen failed: " << ec.message() << std::endl;
    running_ = false;
    return false;
  }

  doAccept();

  threads_.reserve(static_cast<size_t>(io_threads_));
  for (int i = 0; i < io_threads_; ++i) {
    threads_.emplace_back([this]() {
      ioc_.run();
    });
  }
  return true;
}

void WsServer::stop()
{
  if (!running_.exchange(false)) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    for (auto & kv : sessions_) {
      kv.second->close();
    }
    sessions_.clear();
  }

  if (acceptor_) {
    beast::error_code ec;
    acceptor_->close(ec);
  }
  ioc_.stop();

  for (auto & t : threads_) {
    if (t.joinable()) {
      t.join();
    }
  }
  threads_.clear();
}

void WsServer::doAccept()
{
  if (!running_) {
    return;
  }
  acceptor_->async_accept(
    net::make_strand(ioc_),
    [this](beast::error_code ec, tcp::socket socket) {
      if (!ec && running_) {
        ClientId id = next_client_id_.fetch_add(1, std::memory_order_relaxed);
        std::make_shared<HttpSession>(std::move(socket), *this, doc_root_, id)->run();
      }
      if (running_) {
        doAccept();
      }
    });
}

void WsServer::registerSession(ClientId id, std::shared_ptr<WsSession> session)
{
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    sessions_[id] = std::move(session);
  }
  if (on_connect_) {
    on_connect_(id);
  }
}

void WsServer::unregisterSession(ClientId id)
{
  bool removed = false;
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    removed = (sessions_.erase(id) > 0);
  }
  if (removed && on_disconnect_) {
    on_disconnect_(id);
  }
}

void WsServer::dispatchTextMessage(ClientId id, const std::string & msg)
{
  if (on_text_) {
    on_text_(id, msg);
  }
}

void WsServer::setClientChannels(ClientId id, uint32_t channel_mask)
{
  std::lock_guard<std::mutex> lock(sessions_mutex_);
  auto it = sessions_.find(id);
  if (it != sessions_.end()) {
    it->second->setChannels(channel_mask);
  }
}

bool WsServer::hasSubscribers(uint32_t channel_mask) const
{
  std::lock_guard<std::mutex> lock(sessions_mutex_);
  for (const auto & kv : sessions_) {
    if ((kv.second->channels() & channel_mask) != 0) {
      return true;
    }
  }
  return false;
}

size_t WsServer::clientCount() const
{
  std::lock_guard<std::mutex> lock(sessions_mutex_);
  return sessions_.size();
}

void WsServer::sendText(ClientId id, const std::string & payload)
{
  std::shared_ptr<WsSession> session;
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    auto it = sessions_.find(id);
    if (it == sessions_.end()) {
      return;
    }
    session = it->second;
  }
  OutgoingFrame f;
  f.is_binary = false;
  f.text = std::make_shared<const std::string>(payload);
  session->enqueue(std::move(f));
}

void WsServer::sendBinary(ClientId id, std::vector<uint8_t> payload)
{
  std::shared_ptr<WsSession> session;
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    auto it = sessions_.find(id);
    if (it == sessions_.end()) {
      return;
    }
    session = it->second;
  }
  OutgoingFrame f;
  f.is_binary = true;
  f.binary = std::make_shared<const std::vector<uint8_t>>(std::move(payload));
  session->enqueue(std::move(f));
}

void WsServer::broadcastText(uint32_t channel_mask, const std::string & payload)
{
  auto shared_text = std::make_shared<const std::string>(payload);
  std::vector<std::shared_ptr<WsSession>> targets;
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    targets.reserve(sessions_.size());
    for (const auto & kv : sessions_) {
      if ((kv.second->channels() & channel_mask) != 0) {
        targets.push_back(kv.second);
      }
    }
  }
  for (auto & s : targets) {
    OutgoingFrame f;
    f.is_binary = false;
    f.text = shared_text;
    s->enqueue(std::move(f));
  }
}

void WsServer::broadcastBinary(uint32_t channel_mask, const std::vector<uint8_t> & payload)
{
  auto shared_bin = std::make_shared<const std::vector<uint8_t>>(payload);
  std::vector<std::shared_ptr<WsSession>> targets;
  {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    targets.reserve(sessions_.size());
    for (const auto & kv : sessions_) {
      if ((kv.second->channels() & channel_mask) != 0) {
        targets.push_back(kv.second);
      }
    }
  }
  for (auto & s : targets) {
    OutgoingFrame f;
    f.is_binary = true;
    f.binary = shared_bin;
    s->enqueue(std::move(f));
  }
}

}  // namespace hbot_web
