// What the language model may do: the tool schemas and the validation of its calls.

#ifndef R550_ASSISTANT_TOOLS_HPP_
#define R550_ASSISTANT_TOOLS_HPP_

#include <map>
#include <string>
#include <variant>

#include "nlohmann/json.hpp"

namespace r550_assistant
{

struct Place
{
  double x_m{};
  double y_m{};
  double yaw_rad{};
};

using Places = std::map<std::string, Place>;

/// Reads `name: [x, y, yaw]` entries. Throws std::runtime_error.
Places load_places(const std::string & path);

struct Move
{
  double vx_m_s{};
  double vy_m_s{};
  double wz_rad_s{};
  double duration_s{};
};

struct NavigateTo
{
  Place place;
};

struct Look
{
  std::string question;
};

struct Follow
{
  std::string target;
};

struct GetStatus
{
};

struct Stop
{
};

/// The message for the model when a call is refused.
struct Refused
{
  std::string reason;
};

using ToolCall = std::variant<Refused, Move, NavigateTo, Look, Follow, GetStatus, Stop>;

/// The `tools` array of a chat completions request.
nlohmann::json tool_schemas(const Places & places);

/// Validates a call; speeds and durations are clamped to their limits.
ToolCall parse_tool_call(
  const std::string & name, const std::string & arguments, const Places & places);

}  // namespace r550_assistant

#endif  // R550_ASSISTANT_TOOLS_HPP_
