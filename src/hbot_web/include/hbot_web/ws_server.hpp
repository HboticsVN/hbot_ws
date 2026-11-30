#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>

#include "hbot_web/types.hpp"

namespace hbot_web {

class WsSession;

// High-performance Boost.Beast HTTP static file + Native WebSocket server.
// Serves /, /manual, /diagnostics and static assets from `doc_root`, and
// upgrades `/ws` to full-duplex JSON + Binary WebSocket connections with
// per-client channel subscriptions and bounded send queues.
class WsServer {
public:
  using TextMessageHandler = std::function<void(ClientId, const std::string &)>;
  using ClientEventHandler = std::function<void(ClientId)>;

  WsServer(
    std::string host,
    uint16_t port,
    std::string doc_root,
    int io_threads = 2);
  ~WsServer();

  void setTextMessageHandler(TextMessageHandler cb);
  void setConnectHandler(ClientEventHandler cb);
  void setDisconnectHandler(ClientEventHandler cb);

  bool start();
  void stop();

  // Channel management
  void setClientChannels(ClientId id, uint32_t channel_mask);
  bool hasSubscribers(uint32_t channel_mask) const;
  size_t clientCount() const;

  // Sending APIs (thread-safe, can be called from any ROS/worker thread)
  void sendText(ClientId id, const std::string & payload);
  void sendBinary(ClientId id, std::vector<uint8_t> payload);
  void broadcastText(uint32_t channel_mask, const std::string & payload);
  void broadcastBinary(uint32_t channel_mask, const std::vector<uint8_t> & payload);

  // Internal session lifecycle hooks
  void registerSession(ClientId id, std::shared_ptr<WsSession> session);
  void unregisterSession(ClientId id);
  void dispatchTextMessage(ClientId id, const std::string & msg);

private:
  void doAccept();

  std::string host_;
  uint16_t port_;
  std::string doc_root_;
  int io_threads_;

  boost::asio::io_context ioc_;
  std::unique_ptr<boost::asio::ip::tcp::acceptor> acceptor_;
  std::vector<std::thread> threads_;
  std::atomic<bool> running_{false};
  std::atomic<ClientId> next_client_id_{1};

  mutable std::mutex sessions_mutex_;
  std::unordered_map<ClientId, std::shared_ptr<WsSession>> sessions_;

  TextMessageHandler on_text_;
  ClientEventHandler on_connect_;
  ClientEventHandler on_disconnect_;
};

}  // namespace hbot_web
