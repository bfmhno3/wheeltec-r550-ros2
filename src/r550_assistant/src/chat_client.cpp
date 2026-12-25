#include "r550_assistant/chat_client.hpp"

#include <curl/curl.h>

#include <memory>

namespace r550_assistant
{
namespace
{

std::size_t append(char * data, std::size_t size, std::size_t count, void * body)
{
  static_cast<std::string *>(body)->append(data, size * count);
  return size * count;
}

int abort_when_stopped(void * stop, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
  return static_cast<const std::stop_token *>(stop)->stop_requested() ? 1 : 0;
}

}  // namespace

ChatReply complete(
  const Service & service, const nlohmann::json & request, const std::stop_token & stop)
{
  const std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(
    curl_easy_init(), curl_easy_cleanup);
  if (!curl) {
    return {.message = std::nullopt, .error = "cannot initialize curl"};
  }
  const std::string url = service.base_url + "/chat/completions";
  const std::string authorization = "Authorization: Bearer " + service.api_key;
  // Invalid UTF-8 in a tool result must not throw.
  const std::string payload =
    request.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  const std::unique_ptr<curl_slist, decltype(&curl_slist_free_all)> headers(
    curl_slist_append(
      curl_slist_append(nullptr, "Content-Type: application/json"), authorization.c_str()),
    curl_slist_free_all);
  std::string body;
  std::stop_token token = stop;

  curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_HTTPHEADER, headers.get());
  curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDSIZE, static_cast<long>(payload.size()));
  curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDS, payload.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, append);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &body);
  curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT, static_cast<long>(service.timeout.count()));
  curl_easy_setopt(curl.get(), CURLOPT_NOSIGNAL, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_NOPROGRESS, 0L);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFOFUNCTION, abort_when_stopped);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFODATA, &token);

  const CURLcode code = curl_easy_perform(curl.get());
  if (code != CURLE_OK) {
    return {.message = std::nullopt, .error = curl_easy_strerror(code)};
  }
  long status = 0;
  curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &status);
  if (status != 200) {
    return {.message = std::nullopt, .error = "HTTP " + std::to_string(status)};
  }

  const auto reply = nlohmann::json::parse(body, nullptr, false);
  const nlohmann::json::json_pointer pointer("/choices/0/message");
  if (reply.is_discarded() || !reply.contains(pointer) || !reply[pointer].is_object()) {
    return {.message = std::nullopt, .error = "malformed reply"};
  }
  return {.message = reply[pointer], .error = {}};
}

}  // namespace r550_assistant
