#include "live/live_dispatch.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

json answer(const live::Dispatcher& d, live::Dispatcher::Peer& peer, const json& request) {
  const std::string line = d.handle_line(request.dump(), peer);
  return line.empty() ? json() : json::parse(line);
}

json call(int id, const std::string& method, const json& params = json::object()) {
  return {{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}};
}

live::Dispatcher make() {
  live::Dispatcher d("secret-token");
  d.add("math.add", live::Method{"Adds a and b.", json::object(), [](const json& p) -> Result<json> {
                                   if (!p.contains("a") || !p.contains("b")) {
                                     return Error{"a and b are needed"};
                                   }
                                   return json(p["a"].get<int>() + p["b"].get<int>());
                                 }});
  d.add("boom", live::Method{"Throws.", json::object(), [](const json&) -> Result<json> {
                               throw std::runtime_error("inside");
                             }});
  return d;
}

}  // namespace

TEST_CASE("live: nothing runs before hello with the right token", "[live]") {
  const live::Dispatcher d = make();
  live::Dispatcher::Peer peer;
  CHECK(answer(d, peer, call(1, "math.add", {{"a", 1}, {"b", 2}}))["error"]["code"] == live::kNotAuthenticated);
  CHECK(answer(d, peer, call(2, "hello", {{"token", "wrong"}}))["error"]["code"] == live::kNotAuthenticated);
  CHECK_FALSE(peer.authenticated);
  const json hello = answer(d, peer, call(3, "hello", {{"token", "secret-token"}}));
  CHECK(hello["result"]["app"] == "LibreCam");
  CHECK(peer.authenticated);
  const json sum = answer(d, peer, call(4, "math.add", {{"a", 1}, {"b", 2}}));
  CHECK(sum["id"] == 4);
  CHECK(sum["result"] == 3);
}

TEST_CASE("live: errors are JSON-RPC errors with a reason", "[live]") {
  const live::Dispatcher d = make();
  live::Dispatcher::Peer peer;
  (void)answer(d, peer, call(1, "hello", {{"token", "secret-token"}}));
  CHECK(json::parse(d.handle_line("{not json", peer))["error"]["code"] == live::kParseError);
  CHECK(answer(d, peer, json{{"id", 2}, {"method", "math.add"}})["error"]["code"] == live::kInvalidRequest);
  CHECK(answer(d, peer, call(3, "nope"))["error"]["code"] == live::kMethodNotFound);
  CHECK(answer(d, peer, json{{"jsonrpc", "2.0"}, {"id", 4}, {"method", "math.add"}, {"params", 5}})["error"]["code"] ==
        live::kInvalidParams);
  const json failed = answer(d, peer, call(5, "math.add", {{"a", 1}}));
  CHECK(failed["error"]["code"] == live::kFailed);
  CHECK(failed["error"]["message"] == "a and b are needed");
  CHECK(answer(d, peer, call(6, "boom"))["error"]["code"] == live::kFailed);
  // A notification (no id) runs but is not answered.
  CHECK(d.handle_line(json{{"jsonrpc", "2.0"}, {"method", "math.add"}, {"params", {{"a", 1}, {"b", 1}}}}.dump(), peer)
            .empty());
}

TEST_CASE("live: methods lists every method; a new token locks out new peers", "[live]") {
  live::Dispatcher d = make();
  live::Dispatcher::Peer peer;
  (void)answer(d, peer, call(1, "hello", {{"token", "secret-token"}}));
  const json methods = answer(d, peer, call(2, "methods"))["result"];
  REQUIRE(methods.is_array());
  CHECK(methods.size() == 4);  // hello, methods, boom, math.add
  d.reset_token("another");
  live::Dispatcher::Peer late;
  CHECK(answer(d, late, call(3, "hello", {{"token", "secret-token"}}))["error"]["code"] == live::kNotAuthenticated);
  CHECK(live::make_token().size() == 32);
  CHECK(live::make_token() != live::make_token());
}
