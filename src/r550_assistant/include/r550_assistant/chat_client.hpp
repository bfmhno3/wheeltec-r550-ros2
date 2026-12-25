// One request to an OpenAI-compatible chat completions service.

#ifndef R550_ASSISTANT_CHAT_CLIENT_HPP_
#define R550_ASSISTANT_CHAT_CLIENT_HPP_

#include <chrono>
#include <optional>
#include <stop_token>
#include <string>

#include "nlohmann/json.hpp"

namespace r550_assistant
{

struct ChatReply
{
  /// The assistant message, absent on failure.
  std::optional<nlohmann::json> message;
  std::string error;
};

struct Service
{
  std::string base_url;
  std::string api_key;
  std::chrono::seconds timeout{30};
};

/// Blocks until the service has answered, failed or `stop` is requested. Needs curl_global_init.
ChatReply complete(
  const Service & service, const nlohmann::json & request, const std::stop_token & stop);

}  // namespace r550_assistant

#endif  // R550_ASSISTANT_CHAT_CLIENT_HPP_
